# FlowSensor — flow sensors and pump loops (cold GPIO16 / hot GPIO26)

Sensor: low-flow Hall water flow sensor, 1/4" quick connect, range 0.05–0.8 L/min (50–800 mL/min), DC 5 V / ≤10 mA, ≤0.35 MPa, liquid ≤60 °C, XH-3P / XH-2P connectors.
Conversion: F = K × Q (Hz, Q in L/min) => Q [mL/min] = 1000 / (K × t), where t is the interval between two rising edges (s).

Calibrated by weighing (water at 21.1 °C, 2026-11-30); all scripts take these from `flow_core.py`:

| Loop | Pump PWM | Flow sensor | K (Hz per L/min) | Valid range |
|---|---|---|---|---|
| cold | channel 0 / GPIO12 (pin 32) | GPIO16 (pin 36) | 232 (±3.8 %) | 83–388 mL/min |
| hot | channel 1 / GPIO13 (pin 33) | GPIO26 (pin 37) | `HOT_K_TABLE`, looked up from pulse frequency (~243 above 150 mL/min) | 60–380 mL/min; no reading below ~60 |

Pick a loop with `--sensor cold|hot` (`step_response.py`, `main.py`, `count_pulse.py`); `--line`, `--pwm-channel`, `--k` still override.
Flow is estimated from the last 5 pulse intervals (one pump stroke ≈ 5 pulses); `--fir-pulses 0` falls back to the 200 ms time window.
Glitch threshold is 5 ms: the shortest real interval at 100 % PWM is 9.9 ms (cold), and 10 ms dropped real pulses.

## Architecture

Flow and temperature run as two processes. The flow process owns the pumps and the flow sensors and runs
the 50 Hz flow loops; the temperature / UI process sends flow targets over a local TCP socket.

```
 temperature / UI process (teammate)                flow process: python3 flow_control.py serve
 ┌───────────────────────────────┐   JSON lines   ┌──────────────────────────────────────────────────┐
 │ temperature.py  PT1000 x3     │  127.0.0.1:5725│ FlowServer      set / state / reset / stop / ping │
 │ temperature loop (~5 Hz)      │◀─────────────▶│ FlowController  50 Hz thread, watchdog, CSV log   │
 │  └ flow_client.FlowClient     │                │  FlowLoop x2    mode machine, feed-forward + PI   │
 │ PiTFT UI                      │                │   ├ gpio_source.GpioEdgeSource  kernel edge times │
 └───────────────────────────────┘                │   ├ flow_core.FlowEstimator     last 5 pulses     │
                                                  │   └ pump_pwm.PumpPwm            sysfs PWM 20 kHz  │
                                                  └──────────────────────────────────────────────────┘
 calibration / analysis tools (one sensor, no server): main.py, count_pulse.py, step_response.py,
 analyze_step.py, plot_flow.py          all outputs go to data/ (CSV, PNG, JSON run settings)
```

- `flow_core.py` holds every flow parameter (K, glitch threshold, FIR length, timeout, cold/hot presets); `flow_control.py`
  holds every control parameter (`LOOPS`: Kc, Ti, PWM→Q table, OPEN/CLOSED thresholds, purge and fault limits).
- Pins: flow uses GPIO12/13 (PWM) and GPIO16/26 (sensors); temperature uses GPIO19/20/21 (SPI) and GPIO4/5/6 (chip selects). Keep them apart.
- Only the flow process touches the pumps. Do not run `step_response.py` or the count scripts while `flow_control.py serve` is running.

## Files

| Group | File | Purpose |
|---|---|---|
| core | `flow_core.py` | Flow algorithm and all sensor parameters: glitch gate (5 ms), FIR over the last 5 pulses (or a 200 ms window), zero timeout (500 ms), K / `HOT_K_TABLE`, `SENSORS` presets. No gpiod dependency |
| core | `gpio_source.py` | libgpiod v2 input. The kernel timestamps edges in its IRQ handler and buffers them (1024 events); the loop reads them non-blocking every tick (no thread) |
| core | `pump_pwm.py` | `PumpPwm`: sysfs hardware PWM (pwmchip0, 20 kHz), keeps the duty file open, writes only on change, `close()` always leaves duty 0 |
| control | `flow_control.py` | Flow process: `FlowLoop` (OFF / PURGE / OPEN / CLOSED / FAULT, feed-forward + PI), `FlowController` (50 Hz thread, watchdogs, CSV log), `FlowServer`; CLI `serve`, `status`, `test`, `selftest` |
| control | `flow_client.py` | `FlowClient` for the temperature / UI process (standard library only) |
| core | `sim_source.py` | Simulated pulses for `--sim`: 300 → 150 → 60 → 0 → ramp 0→300 mL/min, pump ripple, interval jitter, 10 glitches |
| core | `temperature.py` + `temp_cal.json` | Three PT1000 / MAX31865 probes (hot, cold, mix), calibration, fault latching; see its docstring |
| tool | `main.py` | 1 ms loop for one sensor; writes `data/flow_*.csv` (per ms) and `data/edges_*.csv` (per edge) |
| tool | `plot_flow.py` | Plots a `main.py` run (latest by default) |
| calibration | `count_pulse.py` | Pulse counter for weigh calibration; results appended to `data/count_log.csv` |
| calibration | `run_count_pwm_cold.sh`, `run_count_pwm_hot.sh` | Run one pump for a fixed time (sysfs PWM) while `count_pulse.py` counts |
| dynamics | `step_response.py` | Pump PWM steps + flow logging + least-squares FOPDT fit; writes CSV, PNG, run-settings JSON, appends `data/step_log.csv` (uses `pump_pwm.PumpPwm`) |
| dynamics | `analyze_step.py` | Offline re-fit of step runs (numpy only), per-pump summary, SIMC PI; writes `data/step_summary.csv`, `data/step_fit_<run>.png` |
| install | `requirements.txt`, `flowsensor_offline.tar.gz` | Python dependencies; the tarball holds aarch64 wheels (py3.11 / py3.13) and `install_offline.sh` for a Pi without internet |
| data | `data/` | Valid step runs 20261130_213933 (cold), _214112 (cold), _214759 (hot), their fit plots, `step_log.csv`, `step_summary.csv`, `count_log.csv`; `flowctl_<time>.csv` from `flow_control.py` |

## Running

```bash
# Simulation (any PC)
python3 main.py --sim
python3 plot_flow.py                        # plot the latest run in data/, edges paired automatically
python3 plot_flow.py sim_20261203_101500    # plot a given run (prefix, file name or path)

# Hardware: flow sensor signal through 1N5817 (cathode to sensor) + pull-up to 3.3 V
python3 main.py --gpio --sensor cold --duration 30
python3 main.py --gpio --sensor hot  --duration 30
```

Tunable parameters: `--sensor cold --fir-pulses 5 --min-interval 0.005 --timeout 0.5` (defaults at the top of `flow_core.py`;
`--window 0.2` applies only with `--fir-pulses 0`)

## Weigh calibration (count_pulse.py)

```bash
python3 count_pulse.py          # count until q; press q after the pump stops and the outlet stops dripping
python3 count_pulse.py 120      # count for 120 s (pauses not timed)
python3 count_pulse.py 10 --sim # test without hardware
```

While running: `p` / space to pause or resume, `q` to stop; Ctrl-C also saves. At the end, enter the weighed mass (g)
and water temperature (°C) to get mL/pulse, K and mean flow. You can also pass `--mass 152.3 --temp 31` on the command line.

- `data/count_<mode>_<time>.csv`: one row per rising edge (interval, glitch or not), plus start / pause / resume / end events
- `data/count_log.csv`: one summary row per run; repeat each flow level 3 times and compare in this table

## Step response (step_response.py)

```bash
SEQ="--pwm1 60 3 --pwm2 50 4 --pwm3 70 4 --pwm4 50 4 --pwm5 80 4 --pwm6 100 4 --pwm7 80 4"
python3 step_response.py --sensor cold $SEQ        # hardware
python3 step_response.py --sensor hot  $SEQ
python  step_response.py $SEQ --sim                # simulation on a PC

python3 analyze_step.py 20261130_214112=cold 20261130_213933=cold 20261130_214759=hot   # re-fit, summary, PI
python3 analyze_step.py 20261203_101500            # newer runs are labelled from their .json
```

Each segment is `--pwmN <duty%> <seconds>`, run in order of N. The pump stops at the end or on Ctrl-C. Use the first segment as warm-up;
steps from standstill or from a segment with no pulses (cold sensor sometimes needs a kick at start-up) are not fitted.
STBY / AIN1 / AIN2 are hard-wired by default (`-1`); do not use GPIO4/5/6 (MAX31865 chip selects in `temperature.py`).
A sensor/pump pair that is not cold or hot prints a warning. Requires `dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4`.

Results (`data/step_summary.csv`). θ and τ depend on the flow filter, so the PI was re-derived for the 5-pulse FIR;
θ below includes 10 ms for 50 Hz sampling, and the PI is designed for the largest measured gain
(`step_summary.csv` itself still holds the fits through the 200 ms window that was logged during the runs):

| Loop | θ (s) | τ (s) | Gain (mL/min/%) | PI (SIMC, τc = 2θ), used in `flow_control.LOOPS` |
|---|---|---|---|---|
| cold | 0.077 | 0.18 | 2.8–4.6 | Kc = 0.17 %/(mL/min), Ti = 0.18 s |
| hot | 0.079 | 0.24 | 2.8–3.8 | Kc = 0.27 %/(mL/min), Ti = 0.24 s |

With the old 200 ms window: θ ≈ 0.10 s, cold Kc 0.12 / Ti 0.20, hot Kc 0.21 / Ti 0.26 (slower by about 30 %).

## Flow closed loop (flow_control.py)

Each pump runs this every 20 ms: read the new edges → flow from the last 5 pulses → mode → PWM.

| Mode | When | PWM |
|---|---|---|
| OFF | target 0 | 0 |
| PURGE | start from standstill | 100 % for ≥ 1.5 s until 6 pulses arrive (the cold turbine sticks at start); no pulses after 4 s → FAULT |
| OPEN | target below `closed_on` (cold 100, hot 150 mL/min; leaves CLOSED below 85 / 130) | feed-forward from the PWM→Q table, at least 30 % |
| CLOSED | target at or above `closed_on` | feed-forward + PI on a filtered setpoint (2-DOF, no overshoot from setpoint steps) |
| FAULT | no pulses while PWM ≥ 40 % for 2 s, purge timeout, or control-thread stall | 0 until `reset` |

Targets outside the table range are clamped with a warning; an error above 20 % for 5 s in CLOSED is a warning
("cannot reach target"), not a fault — with both pumps on the shared outlet costs 10–20 % flow, which the PI makes up.

```bash
python3 flow_control.py selftest                                  # PI / feed-forward checks, no hardware
python3 flow_control.py test --cold 150 200 150 250 --dwell 5     # one pump, local steps, prints settle / overshoot / ripple
python3 flow_control.py test --hot 180 240 180 --dwell 5
python3 flow_control.py test --hot 180 240 180 --cold 120 160 120 --dwell 6   # both pumps (coupling)
python3 flow_control.py serve                                     # flow process for the temperature side
python3 flow_control.py status                                    # one state snapshot from the running server
```

Every run logs `data/flowctl_<time>.csv` (per tick: target, q, pwm, mode, e, integral per loop, loop lag).

### Interface for the temperature process

```python
from flow_client import FlowClient, FlowClientError

fc = FlowClient()                          # 127.0.0.1:5725
s = fc.set_targets(hot=180, cold=120)      # mL/min, returns the state; call at least every 2 s
s["hot"]["q"], s["hot"]["mode"], s["hot"]["fault"], s["hot"]["warning"]
fc.state(); fc.reset_faults(); fc.stop_pumps(); fc.close()
```

Protocol (one JSON object per line, one reply per request): `{"cmd":"set","hot":180,"cold":120}`, `{"cmd":"state"}`,
`{"cmd":"reset"}`, `{"cmd":"stop"}`, `{"cmd":"ping"}` → `{"ok":true,"state":{...}}` or `{"ok":false,"error":"..."}`.
Per-loop state: `target, r_f, q, pwm, mode, fault, warning, e, integ, n`; plus `t, lag_ms, lag_max_ms, running, targets_age_s, error`.

Safety: no `set` / `ping` for 2 s → both targets 0; control thread silent for 0.5 s → watchdog writes PWM 0 and latches FAULT;
Ctrl-C, SIGTERM, an exception in the control thread and normal exit all write PWM 0.
Run the temperature loop at least 5× slower than the flow loop (5 Hz suggested), so the flow loop has settled (t95 ≈ 0.4–0.6 s) between temperature updates.

## Dependencies

Python dependencies are listed in `requirements.txt`; install them in a virtual environment (Debian / Raspberry Pi OS):

```bash
# System packages: venv, build tools for the gpiod binding, gpioinfo and other CLI tools
sudo apt update
sudo apt install -y python3-venv python3-dev build-essential gpiod

# Virtual environment
python3 -m venv ~/flowenv
source ~/flowenv/bin/activate        # run this in every new terminal
pip install --upgrade pip
pip install -r requirements.txt

# Check that gpiod is v2
python3 -c "import gpiod; print(gpiod.__version__)"
```

- The user must be in the `gpio` group (check with `groups`; if not, `sudo usermod -aG gpio $USER` and log in again).
- The Pi 4 40-pin header GPIO is `/dev/gpiochip0`; confirm with `gpioinfo`.
- Simulation mode only needs numpy and matplotlib and also runs on Windows / Mac.

## Simulation model vs measurement

`sim_source.py` assumes ±15 % pump ripple and 0.4 mL per pump stroke. The step runs measured ripple at 7.7 Hz (50 % PWM)
to 17.7 Hz (100 %) on both pumps, i.e. about 0.33–0.40 mL per stroke, and ±8–12 % on the raw pulse flow — close to the
assumptions. The 200 ms FIR leaves ±1–3 % ripple on `q_fir`; the 5-pulse FIR averages over one pump stroke and leaves about the same or less.
