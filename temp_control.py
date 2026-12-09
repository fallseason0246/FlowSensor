#!/usr/bin/env python3
"""
temp_control.py - closed-loop outlet (mix) temperature for the hot/cold mixing rig.

Runs in the temperature / UI process (pitft_ui.py imports it). Every 0.2 s (5 Hz, at least 5x slower
than the 50 Hz flow loops, as flow_control.py asks):

    T_hot, T_cold, T_mix                      temperature.TemperatureSensors (PT1000 x3, MAX31865)
          |
          v
    r = share of hot water in the total flow
        r    = r_ff + PI(T_set_f - T_mix)     PI gain Kc = KC_NORM / (T_hot - T_cold)
        r_ff = (T_set - T_cold) / (T_hot - T_cold)
          |
          v
    Q_hot = r * Q_total,  Q_cold = (1 - r) * Q_total     (mL/min)
          |
          v
    flow process (python3 flow_control.py serve) through flow_client.FlowClient

Why a ratio: at steady state T_mix = (Q_h*T_h + Q_c*T_c) / (Q_h + Q_c), so the feed-forward r_ff alone
lands close to the setpoint and the PI only removes what it misses (heat loss in the tee, flow error
when both pumps share the outlet, probe offsets). Dividing Kc by the span T_hot - T_cold keeps the loop
gain the same as the hot tank cools. Q_total stays fixed, so the outlet flow does not change when the
temperature setpoint does. Like the flow loops this is 2-DOF: the feed-forward takes the raw setpoint,
the PI a filtered one (SP_TAU_S), so setpoint steps do not overshoot.

Modes
    IDLE       not running, both targets 0 (the flow process still gets a keep-alive every tick)
    MIX        both pumps, PI active. r is limited so that neither pump goes below its minimum flow
    COLD_ONLY  setpoint below what the minimum hot flow allows  -> hot 0, cold = Q_total
    HOT_ONLY   setpoint above what the minimum cold flow allows -> cold 0, hot = Q_total
               (hysteresis between MIX and the one-pump modes, so a pump does not toggle)
    FAULT      both pumps stopped, latched until reset(): latched temperature fault, stale reading,
               T_mix above MIX_MAX_C, a flow loop in FAULT, flow process not reachable
The PI is frozen while a pump is in PURGE (100 % start-up kick) and for HOLD_S afterwards,
and for SP_HOLD_S after every setpoint change (the feed-forward makes the step on its own).

Usage
    python3 temp_control.py selftest                                   # logic + closed-loop sim checks
    python3 temp_control.py run --sim --steps 30 34 27 --dwell 30 --fast   # simulated rig, virtual clock
    python3 temp_control.py run --setpoint 32 --flow 300               # Pi: needs flow_control.py serve
    python3 temp_control.py run --steps 30 34 30 --dwell 60            # setpoint steps + settle summary
    python3 temp_control.py step --ratio 0.3 0.6 0.3 --dwell 40        # open-loop ratio steps -> theta,
                                                                       #   tau and suggested KC_NORM / TI_S
    python3 temp_control.py plot [data/tempctl_<time>.csv]             # plot a run (latest by default)
Every run writes data/tempctl_<time>.csv (one row per tick) and a PNG next to it.

From code (what pitft_ui.py does):
    ctrl, rig = build(sim=False)
    ctrl.start()                       # 5 Hz thread
    ctrl.set_setpoint(32); ctrl.set_total_flow(300); ctrl.run()
    ctrl.state()                       # snapshot for the UI
    ctrl.close()                       # pumps off, sensors closed
"""

from __future__ import annotations

import argparse
import collections
import csv
import math
import random
import sys
import threading
import time
import traceback
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from flow_client import FlowClient, FlowClientError
from flow_control import LOOPS, PI, ff_pwm

HERE = Path(__file__).resolve().parent
DATA_DIR = HERE / "data"

# ======================================================================
# Settings. Retuned on the rig (2026-12): the step test gave dead time ~4.4 s and tau ~4.2 s, and the
# first guess (KC_NORM 0.8, TI_S 4, SP_TAU_S 3, HOLD_S 2) overshot 1-2 C. The feed-forward alone lands
# close to the target, so after a setpoint change the PI waits SP_HOLD_S before it acts, and after a pump
# start (PURGE) it waits HOLD_S while the cold water standing in the pipes is flushed out.
# ======================================================================
PERIOD_S = 0.2           # 5 Hz
KC_NORM = 0.6            # Kc * (T_hot - T_cold): ratio change per unit of (error / span)
TI_S = 5.0               # integral time, s
SP_TAU_S = 5.0           # setpoint filter for the PI (~ probe time constant)
HOLD_S = 12.0            # PI frozen this long after the last PURGE ends
SP_HOLD_S = 10.0         # after a setpoint change: feed-forward only this long (~ dead time + tau), then PI
INTEG_MAX = 0.3          # |integral| limit, in ratio units
SPAN_MIN_C = 3.0         # T_hot - T_cold below this: warn, and use this span in the math
T_SET_MIN_C, T_SET_MAX_C = 10.0, 45.0
MIX_MAX_C = 48.0         # scald guard: T_mix above this -> FAULT, pumps off
STALE_S = 1.0            # temperature reading older than this -> FAULT
Q_TOTAL_DEFAULT = 300.0  # mL/min
Q_TOTAL_MIN = 160.0      # both pumps at their minimum: hot 64 + cold 83 = 147
Q_TOTAL_MAX = 600.0      # two pumps on the shared outlet lose 10-20 %, so not the 354 + 388 of the tables
HISTORY_S = 120.0        # trend kept for the UI

MODES = ("IDLE", "MIX", "COLD_ONLY", "HOT_ONLY", "FAULT")


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def _ok(x) -> bool:
    return x is not None and not (isinstance(x, float) and math.isnan(x))


@dataclass
class TempLoopConfig:
    period_s: float = PERIOD_S
    kc_norm: float = KC_NORM
    ti_s: float = TI_S
    sp_tau_s: float = SP_TAU_S
    hold_s: float = HOLD_S
    sp_hold_s: float = SP_HOLD_S
    integ_max: float = INTEG_MAX
    span_min_c: float = SPAN_MIN_C
    t_set_min_c: float = T_SET_MIN_C
    t_set_max_c: float = T_SET_MAX_C
    mix_max_c: float = MIX_MAX_C
    stale_s: float = STALE_S
    q_total_min: float = Q_TOTAL_MIN
    q_total_max: float = Q_TOTAL_MAX


def flow_range(name: str) -> Tuple[float, float]:
    """(min, max) flow in mL/min that flow_control accepts for one pump (its PWM->Q table)."""
    qs = [q for _, q in LOOPS[name].pwm_q_table]
    return min(qs), max(qs)


# ======================================================================
# The loop itself: pure math, no I/O (unit-tested in selftest)
# ======================================================================
class TempLoop:
    """Setpoint + temperatures -> (Q_hot, Q_cold) targets. Call update() every period_s."""

    def __init__(self, cfg: TempLoopConfig):
        self.cfg = cfg
        self.hot_lo, self.hot_hi = flow_range("hot")
        self.cold_lo, self.cold_hi = flow_range("cold")
        self.pi = PI(kc=1.0, ti=cfg.ti_s, dt=cfg.period_s, u_min=0.0, u_max=1.0)
        self.mode = "MIX"
        self.t_sp_f = float("nan")
        self.r = 0.0
        self.r_ff = 0.0
        self.e = 0.0
        self.sp_prev = float("nan")
        self.sp_hold = 0.0

    def ratio_bounds(self, q_total: float) -> Tuple[float, float]:
        """Range of r that keeps both pumps inside their flow range at this total flow."""
        lo = max(self.hot_lo / q_total, 1.0 - self.cold_hi / q_total)
        hi = min(1.0 - self.cold_lo / q_total, self.hot_hi / q_total)
        return lo, hi

    def reachable(self, q_total: float, t_hot: float, t_cold: float) -> Tuple[float, float]:
        """Lowest / highest T_mix with both pumps running (mixing model, no heat loss)."""
        lo, hi = self.ratio_bounds(q_total)
        span = t_hot - t_cold
        return t_cold + lo * span, t_cold + hi * span

    def start(self, t_set: float, q_total: float, t_hot: float, t_cold: float, t_mix: float) -> None:
        """Called when a run starts: pick the mode without hysteresis, integral 0, filtered setpoint
        starts at the measured T_mix (bumpless: the PI does not fight the feed-forward at start)."""
        span = max(t_hot - t_cold, self.cfg.span_min_c)
        r_ff = (t_set - t_cold) / span
        lo, hi = self.ratio_bounds(q_total)
        self.mode = "COLD_ONLY" if r_ff < lo / 2 else "HOT_ONLY" if r_ff > (1 + hi) / 2 else "MIX"
        self.pi.integ = 0.0
        self.t_sp_f = t_mix if _ok(t_mix) else t_set
        self.sp_prev, self.sp_hold = t_set, 0.0

    def update(self, t_set: float, q_total: float, t_hot: float, t_cold: float, t_mix: float,
               pi_enabled: bool) -> Tuple[float, float]:
        cfg = self.cfg
        span = max(t_hot - t_cold, cfg.span_min_c)
        r_ff = (t_set - t_cold) / span
        lo, hi = self.ratio_bounds(q_total)

        # setpoint change: the feed-forward does the step, the PI waits until the outlet has responded
        if t_set != self.sp_prev:
            if _ok(self.sp_prev):
                self.sp_hold = cfg.sp_hold_s
            self.sp_prev = t_set
        sp_holding = self.sp_hold > 0
        self.sp_hold = max(0.0, self.sp_hold - cfg.period_s)

        # one-pump modes with hysteresis: leave MIX at halfway to the bound, come back at the bound
        prev = self.mode
        if self.mode == "MIX":
            if r_ff < lo / 2:
                self.mode = "COLD_ONLY"
            elif r_ff > (1 + hi) / 2:
                self.mode = "HOT_ONLY"
        elif self.mode == "COLD_ONLY" and r_ff > lo:
            self.mode = "MIX"
        elif self.mode == "HOT_ONLY" and r_ff < hi:
            self.mode = "MIX"
        if self.mode == "MIX" and prev != "MIX":
            self.pi.integ = 0.0
            self.t_sp_f = t_mix if _ok(t_mix) else t_set

        self.r_ff = r_ff
        if self.mode == "COLD_ONLY":
            self.r, self.e = 0.0, 0.0
            return 0.0, min(q_total, self.cold_hi)
        if self.mode == "HOT_ONLY":
            self.r, self.e = 1.0, 0.0
            return min(q_total, self.hot_hi), 0.0

        if not _ok(self.t_sp_f):
            self.t_sp_f = t_set
        self.t_sp_f += (t_set - self.t_sp_f) * min(1.0, cfg.period_s / cfg.sp_tau_s)
        ff = _clamp(r_ff, 0.0, 1.0)
        self.pi.kc = cfg.kc_norm / span
        self.pi.ti = cfg.ti_s
        self.pi.u_min, self.pi.u_max = lo, hi
        if pi_enabled and not sp_holding and _ok(t_mix):
            r = self.pi.update(self.t_sp_f, t_mix, ff)
            self.e = t_set - t_mix
        else:                                   # frozen: feed-forward + the integral we have
            r = _clamp(ff + self.pi.integ, lo, hi)
            self.e = (t_set - t_mix) if _ok(t_mix) else 0.0
        self.pi.integ = _clamp(self.pi.integ, -cfg.integ_max, cfg.integ_max)
        self.r = r
        return r * q_total, (1.0 - r) * q_total


# ======================================================================
# Controller: sensors + loop + flow client + safety + log, one 5 Hz thread
# ======================================================================
class TempController:
    def __init__(self, sensors, flow, cfg: Optional[TempLoopConfig] = None, rig: "SimRig" = None,
                 log: bool = True, clock=time.monotonic):
        self.ts, self.flow, self.rig = sensors, flow, rig
        self.cfg = cfg or TempLoopConfig()
        self.loop = TempLoop(self.cfg)
        self.clock = clock
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._stop_evt = threading.Event()

        # commands (set from the UI thread)
        self.running = False
        self.t_set = 30.0
        self.q_total = Q_TOTAL_DEFAULT
        self.manual_r: Optional[float] = None      # open-loop ratio (step command); None = PI

        # status
        self.mode = "IDLE"
        self.fault: Optional[str] = None
        self.warnings: List[str] = []
        self.reading = None
        self.flow_state: Optional[dict] = None
        self.flow_error: Optional[str] = None
        self.q_hot_tgt = self.q_cold_tgt = 0.0
        self._last_tgt = (0.0, 0.0)
        self._unsettled_t = 0.0
        self._start_pending = False
        self._t0: Optional[float] = None
        self.t = 0.0
        self.history = collections.deque(maxlen=int(HISTORY_S / self.cfg.period_s))

        self.log = log
        self.log_path: Optional[Path] = None
        self._log_fh = None
        self._log_w = None
        self.rows: List[dict] = []                  # kept for run summaries / plots

    # ---- commands (thread-safe) ----
    def run(self) -> None:
        with self._lock:
            if self.fault is None and not self.running:
                self.running = True
                self._start_pending = True

    def stop(self) -> None:
        with self._lock:
            self.running = False

    def toggle(self) -> None:
        if self.fault:
            self.reset()
        elif self.running:
            self.stop()
        else:
            self.run()

    def set_setpoint(self, t: float) -> float:
        with self._lock:
            self.t_set = round(_clamp(float(t), self.cfg.t_set_min_c, self.cfg.t_set_max_c), 2)
            return self.t_set

    def set_total_flow(self, q: float) -> float:
        with self._lock:
            self.q_total = round(_clamp(float(q), self.cfg.q_total_min, self.cfg.q_total_max), 1)
            return self.q_total

    def set_manual_ratio(self, r: Optional[float]) -> None:
        with self._lock:
            self.manual_r = None if r is None else _clamp(float(r), 0.0, 1.0)

    def reset(self) -> None:
        """Clear latched faults here, in the temperature sensors and in the flow process. Stays IDLE."""
        with self._lock:
            self.fault = None
            self.running = False
            self.mode = "IDLE"
        try:
            self.ts.clear_faults()
        except Exception as e:
            print(f"clear temperature faults: {e}")
        try:
            self.flow.reset_faults()
        except FlowClientError as e:
            self.flow_error = str(e)

    # ---- thread ----
    def start(self) -> None:
        if self._thread:
            return
        self._stop_evt.clear()

        def loop():
            nxt = self.clock()
            while not self._stop_evt.is_set():
                try:
                    self.step()
                except Exception as e:            # never leave the pumps running on a bug
                    traceback.print_exc()
                    self._latch(f"controller error: {type(e).__name__}: {e}")
                    self._send(0.0, 0.0)
                nxt += self.cfg.period_s
                self._stop_evt.wait(max(0.0, nxt - self.clock()))

        self._thread = threading.Thread(target=loop, name="temp-control", daemon=True)
        self._thread.start()

    def close(self) -> None:
        """Stop the thread, both pumps off, close sensors, flow client and log."""
        if self._thread:
            self._stop_evt.set()
            self._thread.join(timeout=2)
            self._thread = None
        self.running = False
        try:
            self.flow.stop_pumps()
        except FlowClientError as e:
            print(f"stop pumps: {e} (the flow process stops them by itself within 2 s)")
        for part in (self.flow, self.ts, self.rig):
            try:
                if part is not None:
                    part.close()
            except Exception as e:
                print(f"close {type(part).__name__}: {e}")
        if self._log_fh:
            self._log_fh.close()
            self._log_fh = None

    def __enter__(self) -> "TempController":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ---- one tick ----
    def _read(self):
        if self.ts._thread is not None:              # background sampling running: newest sample
            return self.ts.latest()
        return self.ts.read_once()

    def _latch(self, reason: str) -> None:
        with self._lock:
            if self.fault is None:
                self.fault = reason
                print(f"\nFAULT: {reason}")
            self.running = False
            self.mode = "FAULT"

    def _send(self, q_hot: float, q_cold: float) -> Optional[dict]:
        try:
            fs = self.flow.set_targets(hot=q_hot, cold=q_cold)
            self.flow_state, self.flow_error = fs, None
            return fs
        except FlowClientError as e:
            self.flow_state, self.flow_error = None, str(e)
            return None

    def step(self, now: Optional[float] = None) -> None:
        now = self.clock() if now is None else now
        if self._t0 is None:
            self._t0 = now
        self.t = now - self._t0
        cfg = self.cfg
        r = self._read()
        self.reading = r
        with self._lock:
            running, t_set, q_tot, manual_r = self.running, self.t_set, self.q_total, self.manual_r
            start_pending, self._start_pending = self._start_pending, False

        warnings: List[str] = []
        th = tc = tm = float("nan")
        valid = False
        if r is not None:
            th, tc, tm = r.t_hot, r.t_cold, r.t_mix
            valid = all(r.valid.values())
            if valid and not r.mix_plausible:
                warnings.append("T_mix outside the source temperatures")
            if valid and th - tc < cfg.span_min_c:
                warnings.append(f"hot only {th - tc:.1f} C above cold")
            if not valid and not r.fault_latched:
                warnings.append("temperature sample invalid: " +
                                "; ".join(f"{k} {v}" for k, v in r.faults.items() if v))

        # ---- safety checks (only while running; IDLE shows them as warnings) ----
        fault = None
        fs = self.flow_state
        if r is None or r.age_s > cfg.stale_s:
            fault = "temperature reading stale"
        elif r.fault_latched:
            fault = f"temperature: {r.fault_reason}"
        elif valid and tm > cfg.mix_max_c:
            fault = f"T_mix {tm:.1f} C above {cfg.mix_max_c:g} C"
        elif self.flow_error:
            fault = f"flow process: {self.flow_error}"
        elif fs:
            for name in ("hot", "cold"):
                if fs.get(name, {}).get("mode") == "FAULT":
                    fault = f"{name} pump: {fs[name].get('fault')}"
        if running and fault:
            self._latch(fault)
            running = False
        elif fault and not self.fault:
            warnings.append(fault)

        # ---- control ----
        q_hot = q_cold = 0.0
        if running:
            if start_pending:
                self.loop.start(t_set, q_tot, th, tc, tm)
                self._unsettled_t = now
            settled = fs is not None and all(
                fs[n]["mode"] in ("OPEN", "CLOSED") for n in ("hot", "cold")
                if n in fs and fs[n]["target"] > 0)
            if not settled:
                self._unsettled_t = now
            pi_enabled = settled and now - self._unsettled_t >= cfg.hold_s
            if not valid:
                q_hot, q_cold = self._last_tgt            # one bad sample: hold the last targets
            elif manual_r is not None:
                q_hot, q_cold = manual_r * q_tot, (1.0 - manual_r) * q_tot
                self.loop.mode, self.loop.r, self.loop.r_ff = "MIX", manual_r, manual_r
            else:
                q_hot, q_cold = self.loop.update(t_set, q_tot, th, tc, tm, pi_enabled)
            with self._lock:
                if self.running:
                    self.mode = self.loop.mode
            if valid and manual_r is None:
                if t_set > th:
                    warnings.append(f"setpoint above hot tank ({th:.1f} C)")
                elif t_set < tc:
                    warnings.append(f"setpoint below cold water ({tc:.1f} C)")
                elif self.loop.mode == "MIX" and self.loop.r in self.loop.ratio_bounds(q_tot):
                    warnings.append("ratio at its limit (a pump at min / max flow)")
        else:
            with self._lock:
                self.mode = "FAULT" if self.fault else "IDLE"
        self._last_tgt = (q_hot, q_cold)
        self.q_hot_tgt, self.q_cold_tgt = q_hot, q_cold
        fs = self._send(q_hot, q_cold)
        if fs:
            for name in ("hot", "cold"):
                if fs.get(name, {}).get("warning"):
                    warnings.append(f"{name}: {fs[name]['warning']}")
        self.warnings = warnings

        q_hot_meas = fs["hot"]["q"] if fs and "hot" in fs else float("nan")
        q_cold_meas = fs["cold"]["q"] if fs and "cold" in fs else float("nan")
        self.history.append((round(self.t, 2), t_set, tm, th, tc, q_hot, q_cold, q_hot_meas, q_cold_meas))
        self._log_row({
            "t_s": f"{self.t:.2f}", "mode": self.mode, "T_set": f"{t_set:.2f}",
            "T_set_f": f"{self.loop.t_sp_f:.3f}", "T_hot": f"{th:.3f}", "T_cold": f"{tc:.3f}",
            "T_mix": f"{tm:.3f}", "r_ff": f"{self.loop.r_ff:.4f}", "r": f"{self.loop.r:.4f}",
            "integ": f"{self.loop.pi.integ:.4f}", "Q_total": f"{q_tot:g}",
            "Qh_tgt": f"{q_hot:.1f}", "Qc_tgt": f"{q_cold:.1f}",
            "Qh": f"{q_hot_meas:.1f}", "Qc": f"{q_cold_meas:.1f}",
            "mode_hot": fs["hot"]["mode"] if fs and "hot" in fs else "",
            "mode_cold": fs["cold"]["mode"] if fs and "cold" in fs else "",
            "fault": self.fault or "", "warnings": " | ".join(warnings)})

    def _log_row(self, row: dict) -> None:
        self.rows.append(row)
        if not self.log:
            return
        if self._log_w is None:
            DATA_DIR.mkdir(exist_ok=True)
            tag = "sim" if self.rig else "rig"
            self.log_path = DATA_DIR / f"tempctl_{tag}_{datetime.now():%Y%m%d_%H%M%S}.csv"
            self._log_fh = open(self.log_path, "w", newline="")
            self._log_w = csv.DictWriter(self._log_fh, fieldnames=list(row))
            self._log_w.writeheader()
        self._log_w.writerow(row)
        if len(self.rows) % 25 == 0:
            self._log_fh.flush()

    # ---- snapshot for the UI ----
    def state(self) -> dict:
        r = self.reading
        fs = self.flow_state or {}
        lo_hi = (float("nan"), float("nan"))
        if r is not None and all(r.valid.values()):
            lo_hi = self.loop.reachable(self.q_total, r.t_hot, r.t_cold)
        return {
            "t": self.t, "mode": self.mode, "running": self.running, "fault": self.fault,
            "warnings": list(self.warnings), "t_set": self.t_set, "q_total": self.q_total,
            "t_hot": r.t_hot if r else float("nan"), "t_cold": r.t_cold if r else float("nan"),
            "t_mix": r.t_mix if r else float("nan"),
            "cold_fixed": getattr(self.ts, "cold_fixed", None) is not None,
            "r": self.loop.r, "r_ff": self.loop.r_ff, "reach": lo_hi,
            "flow": {n: {"target": tg, "q": fs.get(n, {}).get("q", float("nan")),
                         "mode": fs.get(n, {}).get("mode", "?")}
                     for n, tg in (("hot", self.q_hot_tgt), ("cold", self.q_cold_tgt))},
            "flow_error": self.flow_error, "sim": self.rig is not None,
            "history": list(self.history),
        }


# ======================================================================
# Simulated rig (--sim): tanks, pumps with purge, mixing tee with heat loss,
# transport delay by volume, probe lag. Drives temperature.py's simulated MAX31865s,
# so the real driver, filter and fault checks run too.
# ======================================================================
class SimRig:
    DT = 0.02

    def __init__(self, ts, t_hot: float = 40.0, t_cold: float = 20.0, t_amb: float = 22.0,
                 hot_cooling_c_per_min: float = 0.3, flow_err: Optional[Dict[str, float]] = None,
                 shared_loss: float = 0.12, pump_tau_s: float = 0.25, dead_ml: float = 2.0,
                 probe_tau_s: float = 2.5, loss_k: float = 12.0, seed: int = 5725):
        self.ts = ts
        self.t_hot = t_hot
        self.t_cold = ts.cold_fixed if getattr(ts, "cold_fixed", None) is not None else t_cold
        self.t_amb = t_amb
        self.cooling = hot_cooling_c_per_min / 60.0
        self.flow_err = flow_err if flow_err is not None else {"hot": 0.06, "cold": -0.03}
        self.shared_loss = shared_loss          # both pumps on: OPEN-mode flow this much lower
        self.pump_tau = pump_tau_s
        self.dead_ml = dead_ml                  # tee -> probe volume
        self.probe_tau = probe_tau_s
        self.loss_k = loss_k                    # heat loss: T_out = T_amb + (T - T_amb)*exp(-loss_k/Q)
        self.rand = random.Random(seed)
        self.pumps = {n: {"target": 0.0, "q": 0.0, "mode": "OFF", "t_mode": 0.0, "warning": None,
                          "fault": None} for n in ("hot", "cold")}
        self.t = 0.0
        self.vol = 0.0
        self.pipe = collections.deque([(0.0, t_amb)])
        self.t_probe = t_amb
        self.lock = threading.RLock()
        self._thread = None
        self._stop = threading.Event()
        self._push()

    # pumps follow flow_control.FlowLoop: clamp, PURGE at full flow, OPEN below closed_on
    def set_target(self, name: str, q: float) -> None:
        lo, hi = flow_range(name)
        p = self.pumps[name]
        q = float(q)
        p["warning"] = None
        if q <= 0:
            q = 0.0
        elif q < lo:
            q, p["warning"] = lo, f"target below minimum, using {lo:.0f}"
        elif q > hi:
            q, p["warning"] = hi, f"target above maximum, using {hi:.0f}"
        p["target"] = q

    def advance(self, seconds: float) -> None:
        with self.lock:
            n = max(1, int(round(seconds / self.DT)))
            for _ in range(n):
                self._tick(self.DT)
            self._push()

    def _tick(self, dt: float) -> None:
        self.t += dt
        both = all(p["target"] > 0 for p in self.pumps.values())
        for name, p in self.pumps.items():
            cfg = LOOPS[name]
            if p["mode"] == "FAULT":
                q_ss = 0.0
            elif p["target"] <= 0:
                p["mode"], q_ss = "OFF", 0.0
            else:
                if p["mode"] == "OFF":
                    p["mode"], p["t_mode"] = "PURGE", self.t
                if p["mode"] == "PURGE" and self.t - p["t_mode"] >= cfg.purge_s:
                    p["mode"] = "CLOSED" if p["target"] >= cfg.closed_on else "OPEN"
                elif p["mode"] == "OPEN" and p["target"] >= cfg.closed_on:
                    p["mode"] = "CLOSED"
                elif p["mode"] == "CLOSED" and p["target"] < cfg.closed_off:
                    p["mode"] = "OPEN"
                if p["mode"] == "PURGE":
                    q_ss = flow_range(name)[1] * (1 - (self.shared_loss if both else 0))
                elif p["mode"] == "CLOSED":
                    q_ss = p["target"]
                else:                                 # OPEN: feed-forward only, table error shows
                    q_ss = p["target"] * (1 + self.flow_err[name] - (self.shared_loss if both else 0))
            p["q"] += (q_ss - p["q"]) * min(1.0, dt / self.pump_tau)

        qh, qc = self.pumps["hot"]["q"], self.pumps["cold"]["q"]
        q = qh + qc
        self.t_hot = max(self.t_cold + 5.0, self.t_hot - self.cooling * dt)
        if q > 1.0:
            t_ideal = (qh * self.t_hot + qc * self.t_cold) / q
            t_out = self.t_amb + (t_ideal - self.t_amb) * math.exp(-self.loss_k / q)
            self.vol += q / 60.0 * dt
            self.pipe.append((self.vol, t_out))
        # water at the probe = what entered the tee dead_ml ago (stands still when nothing flows)
        while len(self.pipe) > 1 and self.pipe[1][0] <= self.vol - self.dead_ml:
            self.pipe.popleft()
        t_at_probe = self.pipe[0][1]
        tau = self.probe_tau if q > 1.0 else 60.0      # no flow: probe drifts to room temperature
        target = t_at_probe if q > 1.0 else self.t_amb
        self.t_probe += (target - self.t_probe) * min(1.0, dt / tau)

    def _push(self) -> None:
        sims = self.ts.sim
        sims["hot"].temp_c = self.t_hot
        if "cold" in sims:
            sims["cold"].temp_c = self.t_cold
        sims["mix"].temp_c = self.t_probe

    def flow_state(self) -> dict:
        with self.lock:
            s = {}
            for name, p in self.pumps.items():
                q = p["q"] * (1 + self.rand.gauss(0, 0.01)) if p["q"] > 1 else 0.0
                s[name] = {"target": round(p["target"], 1), "r_f": round(p["target"], 1),
                           "q": round(q, 1), "pwm": round(ff_pwm(p["target"], LOOPS[name].pwm_q_table), 2),
                           "mode": p["mode"], "fault": p["fault"], "warning": p["warning"],
                           "e": round(p["target"] - q, 1), "integ": 0.0, "n": 5}
            s.update(t=round(self.t, 3), lag_ms=0.0, lag_max_ms=0.0, running=True,
                     targets_age_s=0.0, error=None)
            return s

    def inject_probe_fault(self) -> bool:
        """Toggle an open MIX probe (demo of the safety path). Returns the new state."""
        sim = self.ts.sim["mix"]
        sim.fault = 0 if sim.fault else 0x80
        return bool(sim.fault)

    # real-time mode for the UI
    def start(self) -> None:
        def loop():
            nxt = time.monotonic()
            while not self._stop.is_set():
                self.advance(self.DT)
                nxt += self.DT
                self._stop.wait(max(0.0, nxt - time.monotonic()))
        self._thread = threading.Thread(target=loop, name="sim-rig", daemon=True)
        self._thread.start()

    def close(self) -> None:
        if self._thread:
            self._stop.set()
            self._thread.join(timeout=1)
            self._thread = None


class SimFlowClient:
    """Same interface as flow_client.FlowClient, backed by SimRig."""

    def __init__(self, rig: SimRig):
        self.rig = rig

    def set_targets(self, hot: Optional[float] = None, cold: Optional[float] = None) -> dict:
        with self.rig.lock:
            if hot is not None:
                self.rig.set_target("hot", hot)
            if cold is not None:
                self.rig.set_target("cold", cold)
        return self.rig.flow_state()

    def state(self) -> dict:
        return self.rig.flow_state()

    def reset_faults(self) -> dict:
        with self.rig.lock:
            for p in self.rig.pumps.values():
                if p["mode"] == "FAULT":
                    p["mode"], p["fault"] = "OFF", None
        return self.rig.flow_state()

    def stop_pumps(self) -> dict:
        return self.set_targets(0.0, 0.0)

    def ping(self) -> None:
        pass

    def close(self) -> None:
        pass


# ======================================================================
# Wiring it together
# ======================================================================
def build(sim: bool, cold_temp: Optional[float] = None, realtime: bool = True,
          host: str = "127.0.0.1", port: int = 5725, cfg: Optional[TempLoopConfig] = None,
          log: bool = True, rig_kwargs: Optional[dict] = None):
    """Returns (controller, rig). Hardware: PT1000s via pigpio + flow process over TCP.
    Sim: simulated MAX31865s + SimRig (rig is None on hardware)."""
    from temperature import TempConfig, TemperatureSensors
    if sim:
        tcfg = TempConfig(backend="sim", cal_file="", cold_fixed_c=cold_temp)
        rk = rig_kwargs or {}
        ts = TemperatureSensors(tcfg, sim_temps={"hot": rk.get("t_hot", 40.0),
                                                 "cold": rk.get("t_cold", 20.0),
                                                 "mix": rk.get("t_amb", 22.0)})
        rig = SimRig(ts, **rk)
        flow = SimFlowClient(rig)
        if realtime:
            rig.start()
            ts.start(rate_hz=10)
            clock = time.monotonic
        else:
            clock = lambda: rig.t                     # virtual time: run_fast() advances the rig
    else:
        tcfg = TempConfig(cal_file=str(HERE / "temp_cal.json"), cold_fixed_c=cold_temp)
        ts = TemperatureSensors(tcfg)
        ts.start(rate_hz=10)
        flow = FlowClient(host, port)
        try:
            flow.state()
        except FlowClientError as e:
            ts.close()
            sys.exit(f"{e}\nStart the flow process first: python3 flow_control.py serve")
        rig = None
        clock = time.monotonic
    return TempController(ts, flow, cfg, rig=rig, log=log, clock=clock), rig


def run_schedule(ctrl: TempController, rig: Optional[SimRig], schedule, fast: bool,
                 on_segment=None, quiet: bool = False) -> List[Tuple[float, object]]:
    """schedule: list of (value, seconds); on_segment(value) applies a value. Returns
    [(t_start, value)] per segment. fast: virtual clock (sim only); else real time with the thread."""
    seg_t = []
    if fast:
        for val, dur in schedule:
            on_segment(val)
            seg_t.append((ctrl.t, val))
            n = int(round(dur / ctrl.cfg.period_s))
            for _ in range(n):
                rig.advance(ctrl.cfg.period_s)
                ctrl.step()
        return seg_t
    ctrl.start()
    try:
        for val, dur in schedule:
            on_segment(val)
            seg_t.append((ctrl.t, val))
            t_end = time.monotonic() + dur
            while time.monotonic() < t_end:
                time.sleep(0.5)
                if not quiet:
                    print("\r" + status_line(ctrl) + "   ", end="", flush=True)
                if ctrl.fault:
                    raise KeyboardInterrupt
    except KeyboardInterrupt:
        print("\nstopped" + (f" by fault: {ctrl.fault}" if ctrl.fault else " by user"))
    print()
    return seg_t


def status_line(ctrl: TempController) -> str:
    s = ctrl.state()
    f = s["flow"]
    return (f"t={s['t']:6.1f}s {s['mode']:9s} set {s['t_set']:5.1f}  mix {s['t_mix']:5.2f}  "
            f"hot {s['t_hot']:5.2f}  cold {s['t_cold']:5.2f} C | r {s['r']:.3f} | "
            f"Qh {f['hot']['target']:5.0f}/{f['hot']['q']:5.0f} {f['hot']['mode']:6s} "
            f"Qc {f['cold']['target']:5.0f}/{f['cold']['q']:5.0f} {f['cold']['mode']:6s}"
            + (f" | {s['fault']}" if s["fault"] else ""))


def summarize_setpoints(rows: List[dict], seg_t, band: float = 0.5) -> List[dict]:
    """Per segment: settle time into +-band, overshoot, mean / std of the error over the last 30 %."""
    t = [float(r["t_s"]) for r in rows]
    tm = [float(r["T_mix"]) for r in rows]
    out = []
    for i, (t0, sp) in enumerate(seg_t):
        t1 = seg_t[i + 1][0] if i + 1 < len(seg_t) else t[-1] + 1e-9
        idx = [k for k, tt in enumerate(t) if t0 <= tt < t1 and not math.isnan(tm[k])]
        if not idx:
            continue
        prev = tm[idx[0]]
        settle = None
        for k in idx:
            if abs(tm[k] - sp) > band:
                settle = None
            elif settle is None:
                settle = t[k] - t0
        direction = 1 if sp >= prev else -1
        over = max(0.0, max(direction * (tm[k] - sp) for k in idx))
        tail = [tm[k] - sp for k in idx if t[k] >= t1 - 0.3 * (t1 - t0)]
        mean = sum(tail) / len(tail)
        sd = math.sqrt(sum((x - mean) ** 2 for x in tail) / max(1, len(tail) - 1))
        out.append({"segment": i + 1, "setpoint": sp, "settle_s": settle, "overshoot_c": over,
                    "err_mean_c": mean, "err_std_c": sd})
    return out


def fit_ratio_steps(rows: List[dict], seg_t) -> List[dict]:
    """Two-point FOPDT fit (28.3 % / 63.2 %) of T_mix for each ratio step after the first segment."""
    t = [float(r["t_s"]) for r in rows]
    tm = [float(r["T_mix"]) for r in rows]
    span = [float(r["T_hot"]) - float(r["T_cold"]) for r in rows]

    def steady(a, b):
        vals = [x for tt, x in zip(t, tm) if b - 0.2 * (b - a) <= tt < b and not math.isnan(x)]
        return sum(vals) / len(vals) if vals else float("nan")

    res = []
    for i in range(1, len(seg_t)):
        tc, r1 = seg_t[i]
        ta, r0 = seg_t[i - 1]
        tb = seg_t[i + 1][0] if i + 1 < len(seg_t) else t[-1] + 1e-9
        y0, y1 = steady(ta, tc), steady(tc, tb)
        dy = y1 - y0
        sp = [s for tt, s in zip(t, span) if tc <= tt < tb and not math.isnan(s)]
        r = {"step": i, "r_from": r0, "r_to": r1, "T_from": y0, "T_to": y1,
             "gain_c_per_r": dy / (r1 - r0) if r1 != r0 else float("nan"),
             "span_c": sum(sp) / len(sp) if sp else float("nan"), "theta_s": None, "tau_s": None}
        if math.isnan(dy) or abs(dy) < 0.5:
            r["note"] = "change < 0.5 C, not fitted"
            res.append(r)
            continue
        t28 = t63 = None
        for tt, y in zip(t, tm):
            if tt < tc or math.isnan(y):
                continue
            if tt >= tb:
                break
            frac = (y - y0) / dy
            if t28 is None and frac >= 0.283:
                t28 = tt
            if frac >= 0.632:
                t63 = tt
                break
        if t28 is None or t63 is None:
            r["note"] = "never reached 63 %: segment too short"
        else:
            tau = 1.5 * (t63 - t28)
            r.update(theta_s=max(0.0, (t63 - tc) - tau), tau_s=tau, note="")
        res.append(r)
    return res


def plot_csv(path: Path, marks=None) -> Optional[Path]:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed, skipping plot")
        return None
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return None
    g = lambda k: [float(r[k]) if r[k] not in ("", "nan") else float("nan") for r in rows]
    t = g("t_s")
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 7), sharex=True, gridspec_kw={"height_ratios": [3, 2]})
    a1.plot(t, g("T_hot"), color="#d1242f", lw=1, label="T_hot")
    a1.plot(t, g("T_cold"), color="#1f6feb", lw=1, label="T_cold")
    a1.step(t, g("T_set"), where="post", color="k", lw=1, ls="--", label="T_set")
    a1.plot(t, g("T_mix"), color="#8250df", lw=1.8, label="T_mix")
    a1.set_ylabel("Temperature (C)")
    a1.grid(alpha=0.3)
    a1.legend(loc="upper right", fontsize=8)
    a2.plot(t, g("Qh_tgt"), color="#d1242f", lw=1, ls="--", label="Q_hot target")
    a2.plot(t, g("Qh"), color="#d1242f", lw=1.2, label="Q_hot")
    a2.plot(t, g("Qc_tgt"), color="#1f6feb", lw=1, ls="--", label="Q_cold target")
    a2.plot(t, g("Qc"), color="#1f6feb", lw=1.2, label="Q_cold")
    a2.set_ylabel("Flow (mL/min)")
    a2.set_xlabel("Time (s)")
    a2.grid(alpha=0.3)
    ax3 = a2.twinx()
    ax3.plot(t, g("r"), color="#9a6700", lw=1, label="ratio r")
    ax3.set_ylabel("r (hot share)")
    ax3.set_ylim(0, 1)
    h1, l1 = a2.get_legend_handles_labels()
    h2, l2 = ax3.get_legend_handles_labels()
    a2.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8)
    for m in marks or []:
        a1.axvline(m, color="#f59e0b", lw=0.6, ls=":")
    a1.set_title(f"Mix temperature loop - {path.name}")
    fig.tight_layout()
    png = path.with_suffix(".png")
    fig.savefig(png, dpi=120)
    plt.close(fig)
    return png


# ======================================================================
# Self test (no hardware)
# ======================================================================
def selftest() -> int:
    ok = True

    def check(name, cond):
        nonlocal ok
        print(f"  [{'PASS' if cond else 'FAIL'}] {name}")
        ok &= bool(cond)

    cfg = TempLoopConfig()
    print("Ratio math")
    lp = TempLoop(cfg)
    lo, hi = lp.ratio_bounds(300)
    check("bounds keep both pumps in range at 300 mL/min",
          abs(lo * 300 - lp.hot_lo) < 1e-6 and abs((1 - hi) * 300 - lp.cold_lo) < 1e-6)
    lp.start(30, 300, 40, 20, 30)
    qh, qc = lp.update(30, 300, 40, 20, 30, pi_enabled=True)
    check("feed-forward 50/50 for 30 C from 40/20", abs(qh - 150) < 1 and abs(qc - 150) < 1)
    check("total flow kept", abs(qh + qc - 300) < 1e-6)
    lp.start(21, 300, 40, 20, 21)
    qh, qc = lp.update(21, 300, 40, 20, 21, True)
    check("setpoint near cold -> COLD_ONLY, hot 0", lp.mode == "COLD_ONLY" and qh == 0 and qc == 300)
    lp.update(23.0, 300, 40, 20, 21, True)                       # r_ff 0.15 < lo 0.213
    check("hysteresis: stays COLD_ONLY between lo/2 and lo", lp.mode == "COLD_ONLY")
    lp.update(25.0, 300, 40, 20, 21, True)
    check("back to MIX above lo", lp.mode == "MIX")
    lp.start(39.5, 300, 40, 20, 39)
    check("setpoint near hot -> HOT_ONLY", lp.mode == "HOT_ONLY")

    print("Anti-windup")
    lp.start(30, 300, 40, 20, 30)
    for _ in range(500):                                         # measurement stuck far below
        lp.update(30, 300, 40, 20, 20, True)
    check("integral limited", abs(lp.pi.integ) <= cfg.integ_max + 1e-9)
    check("ratio inside bounds", lo - 1e-9 <= lp.r <= hi + 1e-9)

    print("Closed loop on the simulated rig (virtual clock)")
    ctrl, rig = build(sim=True, realtime=False, log=False)
    ctrl.set_total_flow(300)
    seg = run_schedule(ctrl, rig, [(30.0, 40), (34.0, 40), (27.0, 40)], fast=True,
                       on_segment=lambda v: (ctrl.set_setpoint(v), ctrl.run()))
    summ = summarize_setpoints(ctrl.rows, seg)
    for s in summ:
        print(f"    segment {s['segment']}: set {s['setpoint']:g} C, settle {s['settle_s']:.1f} s, "
              f"overshoot {s['overshoot_c']:.2f} C, error {s['err_mean_c']:+.3f} +- {s['err_std_c']:.3f} C")
    check("every segment settles within +-0.5 C", all(s["settle_s"] is not None for s in summ))
    check("steady error < 0.2 C", all(abs(s["err_mean_c"]) < 0.2 for s in summ))
    check("overshoot < 1 C", all(s["overshoot_c"] < 1.0 for s in summ[1:]))
    check("mode MIX", ctrl.mode == "MIX")

    print("Safety")
    rig.inject_probe_fault()
    for _ in range(5):
        rig.advance(0.2)
        ctrl.step()
    check("open MIX probe -> FAULT, pumps 0",
          ctrl.mode == "FAULT" and ctrl.q_hot_tgt == 0 and ctrl.q_cold_tgt == 0 and "mix" in (ctrl.fault or ""))
    ctrl.run()
    ctrl.step()
    check("run() refused while latched", not ctrl.running)
    rig.inject_probe_fault()
    for _ in range(3):
        rig.advance(0.2)
        ctrl.step()
    ctrl.reset()
    ctrl.run()
    for _ in range(5):
        rig.advance(0.2)
        ctrl.step()
    check("reset() then run() works", ctrl.running and ctrl.mode == "MIX")
    rig.pumps["hot"]["mode"], rig.pumps["hot"]["fault"] = "FAULT", "no flow pulses (test)"
    for _ in range(2):
        rig.advance(0.2)
        ctrl.step()
    check("flow loop FAULT -> FAULT", ctrl.mode == "FAULT" and "hot pump" in (ctrl.fault or ""))
    ctrl.reset()
    ctrl.cfg.mix_max_c = 25.0
    ctrl.run()
    for _ in range(10):
        rig.advance(0.2)
        ctrl.step()
    check("scald guard", ctrl.mode == "FAULT" and "above" in (ctrl.fault or ""))
    ctrl.close()

    print("Flow process unreachable")
    from temperature import TempConfig, TemperatureSensors
    ts = TemperatureSensors(TempConfig(backend="sim", cal_file=""))
    c2 = TempController(ts, FlowClient(port=1, timeout_s=0.1), log=False)
    c2.run()
    c2.step()
    c2.step()
    check("no flow process -> FAULT", c2.mode == "FAULT" and "flow process" in (c2.fault or ""))
    c2.close()

    print("\nALL PASSED" if ok else "\nSOME TESTS FAILED")
    return 0 if ok else 1


# ======================================================================
# Command line
# ======================================================================
def _latest_csv() -> Optional[Path]:
    files = sorted(DATA_DIR.glob("tempctl_*.csv"), key=lambda p: p.stat().st_mtime)
    return files[-1] if files else None


def main() -> None:
    ap = argparse.ArgumentParser(description="closed-loop mix temperature (hot / cold ratio)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("selftest", help="logic and simulated closed-loop checks, no hardware")
    for name in ("run", "step"):
        s = sub.add_parser(name)
        s.add_argument("--sim", action="store_true", help="simulated rig, no hardware")
        s.add_argument("--fast", action="store_true", help="with --sim: virtual clock, finishes in seconds")
        s.add_argument("--flow", type=float, default=Q_TOTAL_DEFAULT, help="total flow, mL/min")
        s.add_argument("--dwell", type=float, default=40.0, help="seconds per segment")
        s.add_argument("--cold-temp", type=float, help="fixed cold-water temperature, C (no COLD probe)")
        s.add_argument("--host", default="127.0.0.1")
        s.add_argument("--port", type=int, default=5725)
        s.add_argument("--kc-norm", type=float, default=KC_NORM)
        s.add_argument("--ti", type=float, default=TI_S)
        if name == "run":
            s.add_argument("--setpoint", type=float, default=30.0, help="C (one segment)")
            s.add_argument("--steps", nargs="+", type=float, help="setpoints in C, one per segment")
            s.add_argument("--duration", type=float, help="run time for --setpoint, s (default: until Ctrl-C)")
        else:
            s.add_argument("--ratio", nargs="+", type=float, required=True,
                           help="hot share 0-1 per segment; the first segment is warm-up")
    s = sub.add_parser("plot")
    s.add_argument("csv", nargs="?", help="data/tempctl_*.csv (latest by default)")
    args = ap.parse_args()

    if args.cmd == "selftest":
        sys.exit(selftest())
    if args.cmd == "plot":
        path = Path(args.csv) if args.csv else _latest_csv()
        if not path or not path.exists():
            sys.exit("no tempctl_*.csv found in data/")
        print(f"wrote {plot_csv(path)}")
        return
    if args.fast and not args.sim:
        sys.exit("--fast needs --sim")

    cfg = TempLoopConfig(kc_norm=args.kc_norm, ti_s=args.ti)
    ctrl, rig = build(args.sim, cold_temp=args.cold_temp, realtime=not args.fast,
                      host=args.host, port=args.port, cfg=cfg)
    ctrl.set_total_flow(args.flow)
    seg = []
    try:
        if args.cmd == "run":
            if args.steps:
                sched = [(sp, args.dwell) for sp in args.steps]
            else:
                dur = args.duration or (args.dwell if args.fast else 1e9)
                sched = [(args.setpoint, dur)]
            print(f"setpoints {', '.join(f'{v:g}' for v, _ in sched)} C, total flow {ctrl.q_total:g} mL/min"
                  f"{' (sim)' if args.sim else ''}. Ctrl-C stops the pumps")
            seg = run_schedule(ctrl, rig, sched, args.fast,
                               on_segment=lambda v: (ctrl.set_setpoint(v), ctrl.run()))
            print(status_line(ctrl))
            print("=" * 72)
            print(f"{'#':>2} {'set C':>6} {'settle s':>9} {'overshoot C':>12} {'error C (last 30 %)':>22}")
            for s in summarize_setpoints(ctrl.rows, seg):
                st = "-" if s["settle_s"] is None else f"{s['settle_s']:.1f}"
                print(f"{s['segment']:>2} {s['setpoint']:>6g} {st:>9} {s['overshoot_c']:>12.2f} "
                      f"{s['err_mean_c']:>+13.3f} +- {s['err_std_c']:.3f}")
            print("settle = time until T_mix stays within +-0.5 C of the setpoint")
        else:
            sched = [(r, args.dwell) for r in args.ratio]
            print(f"open-loop ratio steps {', '.join(f'{r:g}' for r in args.ratio)} at {ctrl.q_total:g} mL/min. "
                  f"Ctrl-C stops the pumps")

            def apply(r):
                ctrl.set_manual_ratio(r)
                ctrl.run()
            seg = run_schedule(ctrl, rig, sched, args.fast, on_segment=apply)
            res = fit_ratio_steps(ctrl.rows, seg)
            print("=" * 72)
            fits = []
            for r in res:
                if r["tau_s"] is None:
                    print(f"step {r['step']}: r {r['r_from']:g}->{r['r_to']:g}  {r['note']}")
                    continue
                fits.append(r)
                print(f"step {r['step']}: r {r['r_from']:g}->{r['r_to']:g}  T {r['T_from']:.2f}->{r['T_to']:.2f} C  "
                      f"theta {r['theta_s']:.2f} s  tau {r['tau_s']:.2f} s  gain {r['gain_c_per_r']:.1f} C/r "
                      f"(span {r['span_c']:.1f} C)")
            if fits:
                th = sum(r["theta_s"] for r in fits) / len(fits)
                ta = sum(r["tau_s"] for r in fits) / len(fits)
                gn = sum(r["gain_c_per_r"] / r["span_c"] for r in fits) / len(fits)   # 1.0 = ideal mixing
                tc = max(2 * th, ctrl.cfg.period_s * 2)
                kcn = ta / (gn * (tc + max(th, ctrl.cfg.period_s)))
                ti = min(ta, 4 * (tc + th))
                print(f"mean theta {th:.2f} s, tau {ta:.2f} s, gain/span {gn:.2f} (1.0 = ideal mixing)")
                print(f"SIMC (tau_c = 2 theta): KC_NORM = {kcn:.2f}, TI_S = {ti:.1f}, SP_TAU_S ~ {ta:.1f} "
                      f"-> put them at the top of temp_control.py")
            print("note: the first segment includes the pump start (PURGE) and is not fitted")
    finally:
        ctrl.close()
    if ctrl.log_path:
        png = plot_csv(ctrl.log_path, marks=[t for t, _ in seg])
        print(f"wrote data/{ctrl.log_path.name}" + (f", data/{png.name}" if png else ""))


if __name__ == "__main__":
    main()
