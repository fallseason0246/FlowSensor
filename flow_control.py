"""
flow_control.py - closed-loop flow control for the hot and cold pumps (runs as its own process).

Layers (top to bottom):
    FlowServer       JSON-lines TCP server on 127.0.0.1:5725 - the temperature / UI process talks to
                     it through flow_client.FlowClient (set targets, read state, reset faults)
    FlowController   both loops + one 50 Hz control thread + watchdog + CSV logger
    FlowLoop         one pump: FlowEstimator (flow_core, last 5 pulses) + PI + PumpPwm + mode state machine
    PI / ff_pwm()    feed-forward + proportional + integral, anti-windup, bumpless reset
                     (2-DOF: feed-forward on the raw target, PI on a filtered setpoint)

Hardware below this file: gpio_source.GpioEdgeSource (pulse timestamps), flow_core.FlowEstimator
(pulses -> mL/min), pump_pwm.PumpPwm (sysfs hardware PWM, 20 kHz).

Usage on the Pi:
    python3 flow_control.py serve                                  # flow process: both loops + server
    python3 flow_control.py status                                 # one state snapshot from a running server
    python3 flow_control.py test --cold 150 200 150 250 --dwell 5  # local setpoint steps, no server
    python3 flow_control.py test --hot 180 240 180 --cold 120 160 120 --dwell 6
    python3 flow_control.py selftest                               # PI / feed-forward logic checks

Safety:
    - the client must call set_targets at least every TARGET_TIMEOUT_S (2 s), otherwise both
      targets go to 0 (a crashed temperature process stops the pumps)
    - a control thread that stalls for WATCHDOG_S (0.5 s) gets its pumps zeroed by the watchdog
    - stop() / Ctrl-C / SIGTERM / normal exit always write PWM 0 (hardware PWM would keep running)
"""

from __future__ import annotations

import atexit
import collections
import csv
import json
import queue
import signal
import socketserver
import sys
import threading
import time
import traceback
from dataclasses import dataclass
from datetime import datetime
from enum import Enum
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

CONTROL_PERIOD_S = 0.020        # 50 Hz
TARGET_TIMEOUT_S = 2.0          # no set_targets() for this long -> both targets go to 0
WATCHDOG_S = 0.5                # control thread silent for this long -> pumps zeroed
HOST, PORT = "127.0.0.1", 5725
DATA_DIR = Path(__file__).resolve().parent / "data"


# ======================================================================
# Per-loop settings
#   kc / ti: SIMC, tau_c = 2*theta, from the step runs re-fitted with the 5-pulse FIR
#            (theta incl. 10 ms for 50 Hz sampling: cold 0.077 s, hot 0.079 s;
#             tau cold 0.18 s, hot 0.24 s; largest gain cold 4.64, hot 3.82 mL/min/%)
#   pwm_q_table: single pump, weighed 2026-11-30 (two pumps together give 10-20 % less)
# ======================================================================
@dataclass(frozen=True)
class LoopConfig:
    sensor: str                                   # key in flow_core.SENSORS ("hot" / "cold")
    kc: float                                     # %/(mL/min)
    ti: float                                     # s
    pwm_q_table: Tuple[Tuple[float, float], ...]  # (PWM %, Q mL/min)
    closed_on: float                              # target >= this -> CLOSED (mL/min)
    closed_off: float                             # target <  this -> OPEN   (hysteresis)
    pwm_min: float = 30.0                         # pump stalls below this at 12 V
    pwm_max: float = 100.0
    purge_pwm: float = 100.0                      # start-up kick (cold turbine sticks at start)
    purge_s: float = 1.5                          # minimum purge time
    purge_timeout_s: float = 4.0                  # still no pulses -> FAULT
    purge_pulses: int = 6                         # pulses needed to leave PURGE
    noflow_pwm: float = 40.0                      # PWM above this ...
    noflow_s: float = 2.0                         # ... with zero flow for this long -> FAULT
    err_frac: float = 0.2                         # CLOSED and |error| > 20 % of target ...
    err_s: float = 5.0                            # ... for this long -> warning (not a fault)
    sp_tau_s: float = 0.25                        # PI setpoint filter (~ plant tau + theta); the
                                                  # feed-forward takes the raw target, so the PI only
                                                  # corrects what the feed-forward misses -> no overshoot


LOOPS: Dict[str, LoopConfig] = {
    "cold": LoopConfig(
        sensor="cold", kc=0.17, ti=0.18, sp_tau_s=0.25,
        pwm_q_table=((30, 83), (35, 113), (50, 199), (60, 253), (80, 318), (100, 388)),
        closed_on=100.0, closed_off=85.0,         # cold sensor valid from ~83 mL/min
    ),
    "hot": LoopConfig(
        sensor="hot", kc=0.27, ti=0.24, sp_tau_s=0.30,
        pwm_q_table=((30, 64), (35, 93), (50, 172), (65, 258), (80, 300), (100, 354)),
        closed_on=150.0, closed_off=130.0,        # hot sensor reads low below ~150, nothing below ~60
    ),
}


# ======================================================================
# Feed-forward
# ======================================================================
def ff_pwm(q_target: float, table: Sequence[Tuple[float, float]]) -> float:
    """Target flow (mL/min) -> PWM (%) by linear interpolation of the PWM->Q table (inverted).
    0 for a target <= 0; clamped to the table's PWM range otherwise."""
    if q_target <= 0:
        return 0.0
    pts = sorted(table, key=lambda p: p[1])            # sort by Q
    if q_target <= pts[0][1]:
        return float(pts[0][0])
    for (p0, q0), (p1, q1) in zip(pts, pts[1:]):
        if q_target <= q1:
            return p0 + (p1 - p0) * (q_target - q0) / (q1 - q0)
    return float(pts[-1][0])


# ======================================================================
# PI controller (pure math, no hardware)
# ======================================================================
class PI:
    """
    u = ff + Kc*e + I,   I += (Kc/Ti) * e * dt,   e = setpoint - measurement

    Anti-windup (conditional integration): when u is clamped at u_min/u_max and the error
    would push it further out, the integral is not updated. I itself is kept within
    +-(u_max - u_min).

    Bumpless transfer: reset(u_now, ff, e) sets I so that the next output equals u_now,
    e.g. when switching OPEN -> CLOSED or after PURGE.
    """

    def __init__(self, kc: float, ti: float, dt: float = CONTROL_PERIOD_S,
                 u_min: float = 0.0, u_max: float = 100.0):
        if kc <= 0 or ti <= 0 or dt <= 0 or u_max <= u_min:
            raise ValueError("need kc > 0, ti > 0, dt > 0, u_max > u_min")
        self.kc, self.ti, self.dt = kc, ti, dt
        self.u_min, self.u_max = u_min, u_max
        self.integ = 0.0
        self.saturated = False          # last output was clamped
        self.last = (0.0, 0.0, 0.0)     # (e, p, u) of the last update, for logging

    def reset(self, u_now: float = 0.0, ff: float = 0.0, e: float = 0.0) -> None:
        """Bumpless start: choose I so that ff + Kc*e + I == u_now."""
        span = self.u_max - self.u_min
        self.integ = min(max(u_now - ff - self.kc * e, -span), span)
        self.saturated = False

    def update(self, setpoint: float, measurement: float, ff: float = 0.0) -> float:
        """One control step (call every dt seconds). Returns the clamped output u."""
        e = setpoint - measurement
        p = self.kc * e
        i_new = self.integ + self.kc / self.ti * e * self.dt
        u = ff + p + i_new
        if u > self.u_max:
            u, self.saturated = self.u_max, True
            if e < 0:                   # error pulls back inside: integrating helps
                self.integ = i_new
        elif u < self.u_min:
            u, self.saturated = self.u_min, True
            if e > 0:
                self.integ = i_new
        else:
            self.saturated = False
            self.integ = i_new
        span = self.u_max - self.u_min
        self.integ = min(max(self.integ, -span), span)
        self.last = (e, p, u)
        return u


# ======================================================================
# One pump
# ======================================================================
class Mode(Enum):
    OFF = "OFF"          # PWM 0
    PURGE = "PURGE"      # start-up kick at purge_pwm until pulses are seen
    OPEN = "OPEN"        # feed-forward only (target below the sensor's useful range)
    CLOSED = "CLOSED"    # feed-forward + PI on q_fir
    FAULT = "FAULT"      # PWM 0, latched until reset()


class FlowLoop:
    """
    One pump: FlowEstimator + PI + PumpPwm + mode state machine. Not thread-safe by itself;
    FlowController calls it from its one control thread (under its lock).

    Transitions (evaluated every step):
        OFF    -> PURGE   target > 0
        PURGE  -> CLOSED / OPEN   after purge_s and purge_pulses pulses (by target vs closed_on)
        PURGE  -> FAULT   fewer than purge_pulses pulses after purge_timeout_s
        OPEN   -> CLOSED  target >= closed_on        (PI reset bumpless from the current PWM)
        CLOSED -> OPEN    target <  closed_off
        any    -> OFF     target == 0
        OPEN / CLOSED -> FAULT   PWM >= noflow_pwm with q == 0 for noflow_s
        FAULT  -> OFF     reset()
    A target between 0 and the table's lowest flow is raised to that flow (pwm_min), with a warning.
    """

    def __init__(self, cfg: LoopConfig, estimator, pwm, edges, period_s: float = CONTROL_PERIOD_S):
        self.cfg, self.est, self.pwm, self.edges = cfg, estimator, pwm, edges
        self.name = cfg.sensor
        self.pi = PI(cfg.kc, cfg.ti, dt=period_s, u_min=cfg.pwm_min, u_max=cfg.pwm_max)
        qs = [q for _, q in cfg.pwm_q_table]
        self.q_lo, self.q_hi = min(qs), max(qs)
        self.target = 0.0
        self.mode = Mode.OFF
        self.fault: Optional[str] = None
        self.warning: Optional[str] = None
        self.q = 0.0
        self.n = 0
        self.u = 0.0
        self.e = 0.0
        self.r_f = 0.0                  # filtered setpoint used by the PI
        self.dt = period_s
        self._t_mode = 0
        self._purge_pulses0 = 0
        self._t_noflow: Optional[int] = None
        self._t_err: Optional[int] = None

    # ---- API ----
    def set_target(self, q: float) -> None:
        """Target flow in mL/min (0 = stop). Clamped to the table's flow range."""
        q = float(q)
        if q <= 0:
            self.target, self.warning = 0.0, None
        elif q < self.q_lo:
            self.target, self.warning = self.q_lo, f"target {q:.0f} below minimum, using {self.q_lo:.0f}"
        elif q > self.q_hi:
            self.target, self.warning = self.q_hi, f"target {q:.0f} above maximum, using {self.q_hi:.0f}"
        else:
            self.target = q
            if self.warning and self.warning.startswith("target"):
                self.warning = None

    def step(self, now_ns: int) -> dict:
        """One tick: drain edges into the estimator, read q_fir, run the state machine,
        compute and write the PWM. Returns state()."""
        for ts in self.edges.drain():
            self.est.add_edge(ts)
        self.q, self.n = self.est.fir(now_ns)
        cfg, tgt, q = self.cfg, self.target, self.q

        if self.mode is not Mode.FAULT:
            if tgt <= 0:
                if self.mode is not Mode.OFF:
                    self._enter(Mode.OFF, now_ns)
            elif self.mode is Mode.OFF:
                self._enter(Mode.PURGE, now_ns)

        if self.mode is Mode.PURGE:
            elapsed = (now_ns - self._t_mode) / 1e9
            pulses = self.est.accepted - self._purge_pulses0
            if elapsed >= cfg.purge_s and pulses >= cfg.purge_pulses and q > 0:
                self._enter(Mode.CLOSED if tgt >= cfg.closed_on else Mode.OPEN, now_ns, from_purge=True)
            elif elapsed >= cfg.purge_timeout_s:
                self._enter(Mode.FAULT, now_ns, f"no flow pulses after {cfg.purge_timeout_s:g} s purge")
        elif self.mode is Mode.OPEN and tgt >= cfg.closed_on and q > 0:
            self._enter(Mode.CLOSED, now_ns)
        elif self.mode is Mode.CLOSED and tgt < cfg.closed_off:
            self._enter(Mode.OPEN, now_ns)

        ff = ff_pwm(tgt, cfg.pwm_q_table)
        if self.mode is Mode.PURGE:
            u = cfg.purge_pwm
            self.e = 0.0
        elif self.mode is Mode.OPEN:
            u = max(ff, cfg.pwm_min)
            self.e = tgt - q
        elif self.mode is Mode.CLOSED:
            self.r_f += (tgt - self.r_f) * min(1.0, self.dt / cfg.sp_tau_s)
            u = self.pi.update(self.r_f, q, ff)
            self.e = tgt - q
        else:                                   # OFF / FAULT
            u = 0.0
            self.e = 0.0

        if self.mode in (Mode.OPEN, Mode.CLOSED):
            reason = self._check_faults(u, q, now_ns)
            if reason:
                self._enter(Mode.FAULT, now_ns, reason)
                u = 0.0
        self.u = u
        self.pwm.set_duty(u)
        return self.state()

    def state(self) -> dict:
        """Plain values, safe to copy and to send as JSON."""
        return {"target": round(self.target, 1), "r_f": round(self.r_f, 1), "q": round(self.q, 1),
                "pwm": round(self.u, 2),
                "mode": self.mode.value, "fault": self.fault, "warning": self.warning,
                "e": round(self.e, 1), "integ": round(self.pi.integ, 2), "n": self.n}

    def reset(self) -> None:
        """Clear a latched FAULT (back to OFF; a target > 0 then starts a new purge)."""
        if self.mode is Mode.FAULT:
            self.mode, self.fault = Mode.OFF, None
        self.pi.reset(0.0)
        self._t_noflow = self._t_err = None

    def stop(self) -> None:
        """PWM 0 immediately."""
        self.target = 0.0
        if self.mode is not Mode.FAULT:
            self.mode = Mode.OFF
        self.u = 0.0
        self.pwm.set_duty(0.0)

    # ---- internals ----
    def _enter(self, mode: Mode, now_ns: int, reason: str = "", from_purge: bool = False) -> None:
        prev = self.mode
        self.mode, self._t_mode = mode, now_ns
        self._t_noflow = self._t_err = None
        if mode is Mode.PURGE:
            self._purge_pulses0 = self.est.accepted
        elif mode is Mode.CLOSED:
            ff = ff_pwm(self.target, self.cfg.pwm_q_table)
            self.r_f = self.q if self.q > 0 else self.target     # filter starts at the measured flow
            if from_purge or prev is not Mode.OPEN:
                self.pi.reset(u_now=ff, ff=ff, e=self.r_f - self.q)          # start from feed-forward
            else:
                self.pi.reset(u_now=self.u, ff=ff, e=self.r_f - self.q)      # bumpless from OPEN
        elif mode is Mode.FAULT:
            self.fault = reason or "fault"
            self.pwm.set_duty(0.0)
            self.u = 0.0
        elif mode is Mode.OFF:
            self.pwm.set_duty(0.0)
            self.u = 0.0

    def _check_faults(self, u: float, q: float, now_ns: int) -> Optional[str]:
        cfg = self.cfg
        if u >= cfg.noflow_pwm and q <= 0:
            self._t_noflow = self._t_noflow or now_ns
            if (now_ns - self._t_noflow) / 1e9 >= cfg.noflow_s:
                return f"no flow at {u:.0f}% PWM for {cfg.noflow_s:g} s (blocked, dry or sensor lost)"
        else:
            self._t_noflow = None
        if self.mode is Mode.CLOSED and self.target > 0 and abs(self.target - q) > cfg.err_frac * self.target:
            self._t_err = self._t_err or now_ns
            if (now_ns - self._t_err) / 1e9 >= cfg.err_s:
                self.warning = f"cannot reach target: q {q:.0f} vs {self.target:.0f} mL/min"
        else:
            self._t_err = None
            if self.warning and self.warning.startswith("cannot reach"):
                self.warning = None
        return None


# ======================================================================
# Both pumps + control thread
# ======================================================================
class FlowController:
    """
    fc = FlowController(sensors=("hot", "cold"))
    fc.start()                             # opens GPIO + PWM, starts the 50 Hz thread
    fc.set_targets(hot=180.0, cold=120.0)  # mL/min; must be refreshed within TARGET_TIMEOUT_S
    s = fc.state()                         # {'t', 'lag_ms', 'running', 'error', 'hot': {...}, 'cold': {...}}
    fc.stop()                              # both PWM to 0, release GPIO; also at exit / SIGTERM

    Also a context manager:  with FlowController() as fc: ...
    Every run writes data/flowctl_<time>.csv (one row per tick).
    """

    def __init__(self, sensors: Sequence[str] = ("hot", "cold"),
                 period_s: float = CONTROL_PERIOD_S, log: bool = True, keep_rows: int = 0):
        for s in sensors:
            if s not in LOOPS:
                raise ValueError(f"unknown loop {s!r}, choose from {sorted(LOOPS)}")
        self.sensors = tuple(sensors)
        self.period_s = period_s
        self.loops: Dict[str, FlowLoop] = {}
        self._srcs = []
        self._lock = threading.Lock()
        self._stop_ev = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._wd_thread: Optional[threading.Thread] = None
        self._log_thread: Optional[threading.Thread] = None
        self._log_q: "queue.Queue" = queue.Queue()
        self._log = log
        self.log_path: Optional[Path] = None
        self.rows = collections.deque(maxlen=keep_rows or 1)   # recent rows, for `test` summaries
        self._keep = keep_rows > 0
        self._last_set_ns = 0
        self._heartbeat_ns = 0
        self._stalled = False
        self._t0 = 0
        self._lag_ns = 0
        self._lag_max_ns = 0
        self.error: Optional[str] = None
        self._started = self._stopped = False

    # ---- API ----
    def start(self) -> None:
        """Open edge sources and PWM channels, start control / watchdog / logger threads."""
        from flow_core import FlowEstimator, sensor_params
        from gpio_source import GpioEdgeSource
        from pump_pwm import PumpPwm
        try:
            for name in self.sensors:
                sp = sensor_params(name)
                src = GpioEdgeSource(line=sp["line"])
                self._srcs.append(src)
                pwm = PumpPwm(sp["pwm_channel"])
                est = FlowEstimator(k_hz_per_lpm=sp["k"], k_table=sp["k_table"])
                self.loops[name] = FlowLoop(LOOPS[name], est, pwm, src, self.period_s)
        except BaseException:
            self._close_hw()
            raise
        atexit.register(self.stop)
        if threading.current_thread() is threading.main_thread():
            signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # -> atexit -> stop()
        self._t0 = self._heartbeat_ns = self._last_set_ns = time.monotonic_ns()
        if self._log:
            DATA_DIR.mkdir(exist_ok=True)
            self.log_path = DATA_DIR / f"flowctl_{datetime.now():%Y%m%d_%H%M%S}.csv"
            self._log_thread = threading.Thread(target=self._logger, name="flow-log", daemon=True)
            self._log_thread.start()
        self._thread = threading.Thread(target=self._run, name="flow-control", daemon=True)
        self._wd_thread = threading.Thread(target=self._watchdog, name="flow-watchdog", daemon=True)
        self._started = True
        self._thread.start()
        self._wd_thread.start()

    def stop(self) -> None:
        """Stop the threads, PWM 0 on every pump, release GPIO, close the log. Idempotent."""
        if self._stopped or not self._started:
            return
        self._stopped = True
        self._stop_ev.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
        self._close_hw()
        if self._log_thread:
            self._log_q.put(None)
            self._log_thread.join(timeout=2.0)

    def set_targets(self, hot: Optional[float] = None, cold: Optional[float] = None) -> dict:
        """Set targets in mL/min (None = unchanged), refresh the target watchdog, return state()."""
        with self._lock:
            for name, q in (("hot", hot), ("cold", cold)):
                if q is not None:
                    if name not in self.loops:
                        raise ValueError(f"loop {name!r} is not running")
                    self.loops[name].set_target(q)
            self._last_set_ns = time.monotonic_ns()
        return self.state()

    def keepalive(self) -> None:
        """Refresh the target watchdog without changing targets."""
        self._last_set_ns = time.monotonic_ns()

    def state(self) -> dict:
        with self._lock:
            s = {name: lp.state() for name, lp in self.loops.items()}
        s.update(t=round((time.monotonic_ns() - self._t0) / 1e9, 3),
                 lag_ms=round(self._lag_ns / 1e6, 2), lag_max_ms=round(self._lag_max_ns / 1e6, 2),
                 running=self._started and not self._stopped and self.error is None,
                 targets_age_s=round((time.monotonic_ns() - self._last_set_ns) / 1e9, 2),
                 error=self.error)
        return s

    def reset_faults(self) -> dict:
        with self._lock:
            for lp in self.loops.values():
                lp.reset()
        return self.state()

    def __enter__(self) -> "FlowController":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    # ---- internals ----
    def _run(self) -> None:
        period = int(self.period_s * 1e9)
        next_t = time.monotonic_ns()
        try:
            while not self._stop_ev.is_set():
                next_t += period
                delay = next_t - time.monotonic_ns()
                if delay > 0 and self._stop_ev.wait(delay / 1e9):
                    break
                now = time.monotonic_ns()
                self._lag_ns = now - next_t
                self._lag_max_ns = max(self._lag_max_ns, self._lag_ns)
                if self._lag_ns > period:            # fell behind: do not burst, resync
                    next_t = now
                self._tick(now)
                self._heartbeat_ns = time.monotonic_ns()
        except Exception:
            self.error = traceback.format_exc(limit=3)
            print(f"flow-control thread error, pumps stopped:\n{self.error}", file=sys.stderr)
            with self._lock:
                for lp in self.loops.values():
                    try:
                        lp.stop()
                    except Exception:
                        pass

    def _tick(self, now: int) -> None:
        with self._lock:
            if (now - self._last_set_ns) / 1e9 > TARGET_TIMEOUT_S:
                for lp in self.loops.values():
                    if lp.target > 0:
                        lp.set_target(0)
                        lp.warning = f"no set_targets for {TARGET_TIMEOUT_S:g} s, stopped"
            if self._stalled:
                for lp in self.loops.values():
                    if lp.mode is not Mode.FAULT:
                        lp._enter(Mode.FAULT, now, f"control thread stalled > {WATCHDOG_S:g} s")
                self._stalled = False
            states = {name: lp.step(now) for name, lp in self.loops.items()}
        row = [round((now - self._t0) / 1e9, 4)]
        for name in self.sensors:
            st = states[name]
            row += [st["target"], st["q"], st["pwm"], st["mode"], st["e"], st["integ"]]
        row.append(round(self._lag_ns / 1e3))
        if self._log:
            self._log_q.put(row)
        if self._keep:
            self.rows.append(row)

    def _watchdog(self) -> None:
        while not self._stop_ev.wait(WATCHDOG_S / 5):
            if (time.monotonic_ns() - self._heartbeat_ns) / 1e9 > WATCHDOG_S and not self._stalled:
                self._stalled = True
                for lp in list(self.loops.values()):    # no lock: the control thread may be stuck holding it
                    try:
                        lp.pwm.set_duty(0.0)
                    except Exception:
                        pass
                print("flow watchdog: control thread stalled, pumps zeroed", file=sys.stderr)

    def _logger(self) -> None:
        header = ["t_s"]
        for name in self.sensors:
            header += [f"{name}_{c}" for c in ("target", "q", "pwm", "mode", "e", "integ")]
        header.append("lag_us")
        with open(self.log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(header)
            last_flush = time.monotonic()
            while True:
                try:
                    row = self._log_q.get(timeout=1.0)
                except queue.Empty:
                    row = ()
                if row is None:
                    break
                if row:
                    w.writerow(row)
                if time.monotonic() - last_flush > 1.0:
                    f.flush()
                    last_flush = time.monotonic()

    def _close_hw(self) -> None:
        for lp in self.loops.values():
            try:
                lp.stop()
            except Exception:
                pass
            try:
                lp.pwm.close()
            except Exception:
                pass
        for src in self._srcs:
            try:
                src.stop()
            except Exception:
                pass
        self._srcs = []


# ======================================================================
# IPC: JSON lines over TCP on localhost (client: flow_client.FlowClient)
#   request  {"cmd": "set", "hot": 180, "cold": 120}   reply {"ok": true, "state": {...}}
#            {"cmd": "state"} | {"cmd": "reset"} | {"cmd": "stop"} | {"cmd": "ping"}
#   errors   {"ok": false, "error": "..."}
# ======================================================================
class FlowServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, controller: FlowController, host: str = HOST, port: int = PORT):
        self.fc = controller
        super().__init__((host, port), _Handler)


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        fc: FlowController = self.server.fc
        for line in self.rfile:
            try:
                req = json.loads(line)
                cmd = req.get("cmd")
                if cmd == "set":
                    rep = {"ok": True, "state": fc.set_targets(req.get("hot"), req.get("cold"))}
                elif cmd == "state":
                    rep = {"ok": True, "state": fc.state()}
                elif cmd == "reset":
                    rep = {"ok": True, "state": fc.reset_faults()}
                elif cmd == "stop":
                    rep = {"ok": True, "state": fc.set_targets(*(0.0 if n in fc.loops else None
                                                                 for n in ("hot", "cold")))}
                elif cmd == "ping":
                    fc.keepalive()
                    rep = {"ok": True, "t": time.time()}
                else:
                    rep = {"ok": False, "error": f"unknown cmd {cmd!r}"}
            except Exception as e:
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            self.wfile.write((json.dumps(rep) + "\n").encode())
            self.wfile.flush()


# ======================================================================
# Command line
# ======================================================================
def selftest() -> None:
    """Logic checks for PI and ff_pwm (no hardware, no plant model)."""
    pi = PI(kc=0.12, ti=0.20, dt=0.02)
    # proportional + integral: e = 10 -> p = 1.2, I grows by 0.12/0.2*10*0.02 = 0.12 per step
    u = pi.update(110, 100, ff=50)
    assert abs(u - (50 + 1.2 + 0.12)) < 1e-9, u
    # anti-windup: large positive error at the top limit must not grow I
    pi.reset(u_now=100, ff=95)
    i0 = pi.integ
    for _ in range(100):
        assert pi.update(1000, 0, ff=95) == 100
    assert pi.integ == i0 and pi.saturated
    # ...but a negative error at the top limit is integrated (recovers immediately)
    pi.update(0, 50, ff=95)
    assert pi.integ < i0
    # bumpless: after reset(u_now) with e = 0 the next output equals u_now (+ one I step of 0)
    pi.reset(u_now=63.0, ff=58.0)
    assert abs(pi.update(200, 200, ff=58.0) - 63.0) < 1e-9
    # integral limits
    pi.reset(u_now=500, ff=0)
    assert pi.integ == 100
    # feed-forward table inversion
    tab = LOOPS["cold"].pwm_q_table
    assert ff_pwm(0, tab) == 0 and ff_pwm(199, tab) == 50 and ff_pwm(10, tab) == 30
    assert ff_pwm(1000, tab) == 100 and 50 < ff_pwm(226, tab) < 60
    print("selftest passed: PI (P+I, anti-windup, bumpless reset, limits) and ff_pwm")


def _fmt_state(s: dict) -> str:
    parts = []
    for name in ("hot", "cold"):
        if name in s:
            x = s[name]
            flag = f" !{x['fault']}" if x["fault"] else (f" ({x['warning']})" if x["warning"] else "")
            parts.append(f"{name}: {x['mode']:<6} tgt {x['target']:5.0f} q {x['q']:5.0f} pwm {x['pwm']:5.1f}%{flag}")
    parts.append(f"lag max {s['lag_max_ms']:.1f} ms")
    return " | ".join(parts)


def cmd_serve(args) -> None:
    fc = FlowController(sensors=args.sensors)
    fc.start()
    server = FlowServer(fc, args.host, args.port)
    threading.Thread(target=server.serve_forever, name="flow-server", daemon=True).start()
    print(f"flow server on {args.host}:{args.port}, loops {', '.join(args.sensors)}, "
          f"log {fc.log_path.name if fc.log_path else '-'}; Ctrl-C to stop")
    try:
        while True:
            time.sleep(1.0)
            print("\r" + _fmt_state(fc.state()) + "   ", end="", flush=True)
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        server.shutdown()
        fc.stop()


def cmd_status(args) -> None:
    from flow_client import FlowClient
    with FlowClient(args.host, args.port) as c:
        print(json.dumps(c.state(), indent=2))


def cmd_test(args) -> None:
    plans = {n: v for n, v in (("hot", args.hot), ("cold", args.cold)) if v}
    if not plans:
        raise SystemExit("give --hot and/or --cold target lists, e.g. --cold 150 200 150")
    nseg = max(len(v) for v in plans.values())
    fc = FlowController(sensors=tuple(plans), keep_rows=int((nseg * args.dwell + 10) / CONTROL_PERIOD_S))
    fc.start()
    seg_t = []
    try:
        for i in range(nseg):
            tg = {n: v[min(i, len(v) - 1)] for n, v in plans.items()}
            seg_t.append((fc.state()["t"], tg))
            print(f"\n-- segment {i + 1}/{nseg}: " + ", ".join(f"{n} {q:g} mL/min" for n, q in tg.items()))
            t_end = time.monotonic() + args.dwell
            while time.monotonic() < t_end:
                fc.set_targets(**tg)                 # also refreshes the target watchdog
                time.sleep(0.25)
                print("\r" + _fmt_state(fc.state()) + "   ", end="", flush=True)
    except KeyboardInterrupt:
        print("\nstopped by user")
    finally:
        fc.stop()
    _summarize(fc, seg_t, tuple(plans))


def _summarize(fc: FlowController, seg_t, sensors) -> None:
    rows = list(fc.rows)
    if not rows:
        return
    print(f"\n\nlog: data/{fc.log_path.name if fc.log_path else '-'}   max loop lag {fc.state()['lag_max_ms']:.1f} ms")
    print(f"{'seg':>3} {'loop':>4} {'target':>7} {'mean q':>7} {'ripple':>7} {'settle±5%':>9} {'overshoot':>9} {'pwm':>6}"
          "     (* segment 1 includes the start-up purge at 100 %)")
    t = [r[0] for r in rows]
    for i, (t0, tg) in enumerate(seg_t):
        t1 = seg_t[i + 1][0] if i + 1 < len(seg_t) else t[-1]
        for j, name in enumerate(sensors):
            base = 1 + 6 * j
            seg = [r for r in rows if t0 <= r[0] < t1]
            if not seg:
                continue
            q = [r[base + 1] for r in seg]
            tgt = tg[name]
            tail = q[int(len(q) * 0.6):]
            mean = sum(tail) / len(tail)
            ripple = (max(tail) - min(tail)) / 2
            band = 0.05 * tgt
            settle = None
            for k in range(len(seg)):
                if all(abs(x - tgt) <= band for x in q[k:]):
                    settle = seg[k][0] - t0
                    break
            prev = seg_t[i - 1][1][name] if i > 0 else 0.0
            over = (max(q) - tgt) if tgt >= prev else (tgt - min(q))
            pwm = sum(r[base + 2] for r in seg[int(len(seg) * 0.6):]) / max(1, len(seg) - int(len(seg) * 0.6))
            st = f"{settle:.2f} s" if settle is not None else "never"
            if i == 0:
                st += "*"
            print(f"{i + 1:>3} {name:>4} {tgt:>7.0f} {mean:>7.1f} {ripple:>6.1f}  {st:>9} "
                  f"{max(0.0, over) / tgt * 100:>8.1f}% {pwm:>5.1f}%")


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(description="closed-loop flow control (hot / cold pumps)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("serve", help="run both loops and the TCP server for the temperature process")
    s.add_argument("--sensors", nargs="+", default=["hot", "cold"], choices=sorted(LOOPS))
    s.add_argument("--host", default=HOST)
    s.add_argument("--port", type=int, default=PORT)
    s = sub.add_parser("status", help="print the state of a running server")
    s.add_argument("--host", default=HOST)
    s.add_argument("--port", type=int, default=PORT)
    s = sub.add_parser("test", help="local setpoint steps without the server")
    s.add_argument("--hot", nargs="+", type=float, help="hot targets, mL/min, one per segment")
    s.add_argument("--cold", nargs="+", type=float, help="cold targets, mL/min, one per segment")
    s.add_argument("--dwell", type=float, default=5.0, help="seconds per segment")
    sub.add_parser("selftest", help="PI / feed-forward logic checks (no hardware)")
    args = ap.parse_args()
    {"serve": cmd_serve, "status": cmd_status, "test": cmd_test,
     "selftest": lambda a: selftest()}[args.cmd](args)


if __name__ == "__main__":
    main()
