"""
flow_core.py - flow calculation core (no gpiod dependency, shared by sim and hardware).

Input:  kernel timestamps of rising edges (ns, CLOCK_MONOTONIC)
Output: unfiltered flow q_raw and FIR-filtered flow q_fir (mL/min)

Conversion: F[Hz] = K * Q[L/min]
  => Q[mL/min] = 1000 * F / K = 1e12 / (K * period_ns)

Sensor (replaced 2026-11): low-flow Hall water flow sensor, 1/4" quick connect
  Range 0.05-0.8 L/min, DC 5 V / 10 mA max, <= 0.35 MPa, liquid <= 60 C, IP65
  Connectors XH-3P / XH-2P
  The datasheet gives no K; the values below come from weigh calibration (count_pulse.py,
  water at 21.1 C, 2026-11-30). Two sensors, one per loop - see SENSORS.
"""

from collections import deque

NS_PER_S = 1_000_000_000

# ---------- sensor parameters (all scripts take their defaults from here) ----------
# Cold sensor (GPIO16): single K, valid 83-388 mL/min, error +-3.8 %
# (a line K = 243.1 - 0.053*Q gives +-2 % if ever needed).
K_HZ_PER_LPM = 232.0
# Hot sensor (GPIO26): K drops at low flow (turbine slip), so K is looked up from the
# pulse frequency (Hz) and interpolated linearly. Above ~150 mL/min K ~ 243 (+-3 %);
# no usable reading below ~60 mL/min (about 12 Hz).
HOT_K_TABLE = ((12.5, 197.0), (20.9, 225.0), (42.5, 247.5), (61.1, 237.0), (86.9, 245.0))

# One entry per loop: flow sensor GPIO, pump PWM channel (0 = GPIO12, 1 = GPIO13), K
SENSORS = {
    "cold": {"line": 16, "pwm_channel": 0, "k": K_HZ_PER_LPM, "k_table": None},
    "hot":  {"line": 26, "pwm_channel": 1, "k": 243.0, "k_table": HOT_K_TABLE},
}

Q_MIN_MLMIN = 50.0        # rated min 0.05 L/min (hot sensor reads nothing below ~60)
Q_MAX_MLMIN = 800.0       # rated max 0.8 L/min
# Glitch threshold: shortest real interval at 100 % PWM is 9.9 ms (cold) / 10.75 ms (hot).
# 10 ms dropped real pulses (run 20261130_213933), so keep 5 ms (= 0.5 x shortest).
MIN_INTERVAL_S = 0.005
# Zero timeout: at K=232 the period at 50 mL/min is ~86 ms; 0.5 s is ~6 periods
TIMEOUT_S = 0.500
# FIR: mean period of the last FIR_PULSES intervals. One pump stroke is ~5 sensor pulses
# (4.8-5.8 measured), so 5 pulses averages out the pump ripple while halving the delay
# compared with the old 200 ms time window (theta 0.10 -> 0.055 s in the step data).
# Set fir_pulses=0 to use the time window (fir_window_s) instead.
FIR_PULSES = 5
FIR_WINDOW_S = 0.200


def k_from_table(f_hz: float, table) -> float:
    """K for pulse frequency f_hz: linear interpolation in table ((f, K), ...), clamped at the ends."""
    if f_hz <= table[0][0]:
        return table[0][1]
    for (f0, k0), (f1, k1) in zip(table, table[1:]):
        if f_hz <= f1:
            return k0 + (k1 - k0) * (f_hz - f0) / (f1 - f0)
    return table[-1][1]


def sensor_params(name: str = "cold", line=None, pwm_channel=None, k=None) -> dict:
    """Preset for "cold" / "hot". Explicit line / pwm_channel / k override it;
    an explicit k replaces the K table with that constant."""
    s = SENSORS[name]
    return {
        "sensor": name,
        "line": s["line"] if line is None else line,
        "pwm_channel": s["pwm_channel"] if pwm_channel is None else pwm_channel,
        "k": s["k"] if k is None else k,
        "k_table": s["k_table"] if k is None else None,
    }


def check_pairing(line: int, pwm_channel: int):
    """Warning text if the flow sensor and the pump belong to different loops, else None."""
    pairs = {(s["line"], s["pwm_channel"]): n for n, s in SENSORS.items()}
    if (line, pwm_channel) in pairs:
        return None
    return (f"WARNING: flow sensor GPIO{line} with pump PWM channel {pwm_channel} is not a known pair "
            + ", ".join(f"{n}: GPIO{s['line']} + ch{s['pwm_channel']}" for n, s in SENSORS.items())
            + " - the sensor may not see this pump's flow")


class FlowEstimator:
    def __init__(self,
                 k_hz_per_lpm: float = K_HZ_PER_LPM,
                 fir_window_s: float = FIR_WINDOW_S,      # FIR time window (used if fir_pulses == 0)
                 min_interval_s: float = MIN_INTERVAL_S,  # shorter interval = glitch
                 timeout_s: float = TIMEOUT_S,            # no edge for this long => flow 0
                 max_edges: int = 256,
                 k_table=None,                            # ((f_Hz, K), ...) overrides k
                 fir_pulses: int = FIR_PULSES):           # >0: average the last N intervals
        self.k = k_hz_per_lpm
        self.fir_pulses = max(0, int(fir_pulses))
        self.k_table = tuple(k_table) if k_table else None
        self.win_ns = int(fir_window_s * NS_PER_S)
        self.min_ns = int(min_interval_s * NS_PER_S)
        self.timeout_ns = int(timeout_s * NS_PER_S)

        self.edges = deque(maxlen=max_edges)   # accepted edge timestamps
        self.last_interval_ns = None           # latest valid interval
        self.accepted = 0
        self.rejected = 0

    # ---------- conversion ----------
    def q_from_period(self, period_ns: float) -> float:
        """period (ns) -> flow (mL/min)"""
        if period_ns <= 0:
            return 0.0
        f_hz = NS_PER_S / period_ns
        k = k_from_table(f_hz, self.k_table) if self.k_table else self.k
        return 1000.0 * f_hz / k

    # ---------- input ----------
    def add_edge(self, ts_ns: int) -> bool:
        """Add one rising edge. Returns True if accepted, False if dropped as a glitch."""
        if self.edges:
            dt = ts_ns - self.edges[-1]
            if dt < self.min_ns:
                self.rejected += 1
                return False
            self.last_interval_ns = dt
        self.edges.append(ts_ns)
        self.accepted += 1
        return True

    # ---------- output ----------
    def _timed_out(self, now_ns: int) -> bool:
        return (not self.edges) or (now_ns - self.edges[-1] > self.timeout_ns)

    def raw(self, now_ns: int) -> float:
        """Unfiltered: convert the latest interval directly, hold until the next edge."""
        if self.last_interval_ns is None or self._timed_out(now_ns):
            return 0.0
        return self.q_from_period(self.last_interval_ns)

    def fir(self, now_ns: int):
        """
        FIR (moving average of the pulse period):
          fir_pulses = N > 0: mean period of the last N intervals (N + 1 edges, fewer at start-up).
          fir_pulses = 0: time window - with n >= 2 edges in [now - win, now],
            mean period = (t_newest - t_oldest) / (n - 1); with fewer, the last two edges.
        Also: if the time since the last edge already exceeds the mean period,
          treat "now" as a virtual edge and re-average (an upper bound on flow).
          This lets the reading fall promptly when flow drops, without being
          pulled down by a single long interval.
        Returns (q_fir, n_in_window)
        """
        if len(self.edges) < 2 or self._timed_out(now_ns):
            return 0.0, 0

        last = self.edges[-1]
        if self.fir_pulses:
            n_int = min(self.fir_pulses, len(self.edges) - 1)
            first = self.edges[-1 - n_int]
            n = n_int + 1
        else:
            t0 = now_ns - self.win_ns
            n = 0
            first = None
            for ts in reversed(self.edges):     # newest to oldest
                if ts < t0:
                    break
                first = ts
                n += 1
            if n < 2:
                first, n_int = self.edges[-2], 1
            else:
                n_int = n - 1
        period = (last - first) / n_int

        # Waiting longer than the mean period: assume an edge arrives right now and
        # re-average (upper bound on flow), so the reading decays smoothly
        elapsed = now_ns - last
        if elapsed > period:
            period = (now_ns - first) / (n_int + 1)

        return self.q_from_period(period), n
