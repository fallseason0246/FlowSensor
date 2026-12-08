# FlowSensor — hot/cold mixing rig: flow loops, mix-temperature loop, PiTFT UI

Two pumps (hot / cold) feed one outlet. Each pump has a 50 Hz flow loop (`flow_control.py`); on top of them a 5 Hz
temperature loop (`temp_control.py`) sets the hot/cold split so the outlet reaches the set temperature, and
`pitft_ui.py` shows it all on the PiTFT. Quick look without hardware: `python pitft_ui.py --sim --demo`.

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
 temperature / UI process: python3 pitft_ui.py      flow process: python3 flow_control.py serve
 ┌───────────────────────────────┐   JSON lines   ┌──────────────────────────────────────────────────┐
 │ pitft_ui.py  PiTFT, touch,    │  127.0.0.1:5725│ FlowServer      set / state / reset / stop / ping │
 │              4 GPIO buttons   │◀─────────────▶│ FlowController  50 Hz thread, watchdog, CSV log   │
 │ temp_control.TempController   │                │  FlowLoop x2    mode machine, feed-forward + PI   │
 │  5 Hz: ratio FF + PI, safety  │                │   ├ gpio_source.GpioEdgeSource  kernel edge times │
 │  ├ temperature.py  PT1000 x3  │                │   ├ flow_core.FlowEstimator     last 5 pulses     │
 │  └ flow_client.FlowClient     │                │   └ pump_pwm.PumpPwm            sysfs PWM 20 kHz  │
 └───────────────────────────────┘                └──────────────────────────────────────────────────┘
 calibration / analysis tools (one sensor, no server): main.py, count_pulse.py, step_response.py,
 analyze_step.py, plot_flow.py          all outputs go to data/ (CSV, PNG, JSON run settings)
```

- `flow_core.py` holds every flow parameter (K, glitch threshold, FIR length, timeout, cold/hot presets); `flow_control.py`
  holds every control parameter (`LOOPS`: Kc, Ti, PWM→Q table, OPEN/CLOSED thresholds, purge and fault limits).
- `temp_control.py` holds every temperature-loop parameter (`KC_NORM`, `TI_S`, setpoint and flow limits, `MIX_MAX_C`).
- Pins: flow uses GPIO12/13 (PWM) and GPIO16/26 (sensors); temperature uses GPIO19/20/21 (SPI) and GPIO4/5/6 (chip selects);
  the PiTFT uses SPI0 (GPIO7–11), GPIO24/25 and its buttons GPIO17/22/23/27. Keep them apart.
- Only the flow process touches the pumps. Do not run `step_response.py` or the count scripts while `flow_control.py serve` is running.

## Files

| Group | File | Purpose |
|---|---|---|
| core | `flow_core.py` | Flow algorithm and all sensor parameters: glitch gate (5 ms), FIR over the last 5 pulses (or a 200 ms window), zero timeout (500 ms), K / `HOT_K_TABLE`, `SENSORS` presets. No gpiod dependency |
| core | `gpio_source.py` | libgpiod v2 input. The kernel timestamps edges in its IRQ handler and buffers them (1024 events); the loop reads them non-blocking every tick (no thread) |
| core | `pump_pwm.py` | `PumpPwm`: sysfs hardware PWM (pwmchip0, 20 kHz), keeps the duty file open, writes only on change, `close()` always leaves duty 0 |
| control | `flow_control.py` | Flow process: `FlowLoop` (OFF / PURGE / OPEN / CLOSED / FAULT, feed-forward + PI), `FlowController` (50 Hz thread, watchdogs, CSV log), `FlowServer`; CLI `serve`, `status`, `test`, `selftest` |
| control | `flow_client.py` | `FlowClient` for the temperature / UI process (standard library only) |
| control | `temp_control.py` | Mix-temperature loop: `TempLoop` (ratio feed-forward + PI, one-pump modes), `TempController` (5 Hz thread, safety, CSV log), `SimRig` (simulated rig for `--sim`); CLI `run`, `step`, `plot`, `selftest` |
| UI | `pitft_ui.py` | PiTFT 320×240 demo UI: drag a thermometer to set the temperature, live marker, REACHED / HEATING status, flows; touch / buttons / keyboard; framebuffer or window output |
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

## Mix-temperature closed loop (temp_control.py)

Every 0.2 s: read T_hot / T_cold / T_mix → hot share r of the total flow → flow targets for the flow process.

```
r_ff = (T_set − T_cold) / (T_hot − T_cold)                 mixing model: gets close on its own
r    = r_ff + Kc·e + I,  Kc = KC_NORM / (T_hot − T_cold)     PI removes the rest (heat loss, flow error, probe offsets)
Q_hot = r · Q_total,  Q_cold = (1 − r) · Q_total            outlet flow stays at Q_total when T_set changes
```

The PI acts on a filtered setpoint (`SP_TAU_S`) while the feed-forward takes the raw one, so setpoint steps do not overshoot.
r is limited so neither pump drops below its minimum flow (hot 64, cold 83 mL/min, from `flow_control.LOOPS`); with
Q_total = 300 and 40 / 20 °C tanks both pumps together reach about 24–34 °C. Outside that:

| Mode | When | Targets |
|---|---|---|
| IDLE | not running | 0 / 0 (keep-alive still sent) |
| MIX | both pumps can share the flow | r·Q_total / (1−r)·Q_total, PI active |
| COLD_ONLY | T_set below what the minimum hot flow allows (hysteresis) | hot 0, cold Q_total |
| HOT_ONLY | T_set above what the minimum cold flow allows (hysteresis) | hot Q_total, cold 0 |
| FAULT | latched temperature fault, reading older than 1 s, T_mix > `MIX_MAX_C` (48 °C), a flow loop in FAULT, flow process not reachable | 0 / 0 until reset |

The PI is frozen while a pump is in PURGE (its 100 % start-up kick) and for `HOLD_S` (2 s) after it. One invalid temperature
sample holds the last targets; three in a row latch a fault in `temperature.py`, which stops the pumps here.

```bash
python3 temp_control.py selftest                                    # no hardware: ratio math, modes, faults, closed loop on the sim
python  temp_control.py run --sim --fast --steps 30 34 27 --dwell 40 # simulated rig, virtual clock, finishes in seconds
python3 flow_control.py serve                                       # Pi, terminal 1
python3 temp_control.py run --setpoint 32 --flow 300                # Pi, terminal 2 (headless, Ctrl-C stops the pumps)
python3 temp_control.py run --steps 30 34 30 --dwell 60             # setpoint steps, prints settle time / overshoot / error
python3 temp_control.py step --ratio 0.3 0.6 0.3 --dwell 40         # open-loop ratio steps: theta, tau, suggested KC_NORM / TI_S
python3 temp_control.py plot                                        # re-plot the latest data/tempctl_*.csv
```

Every run writes `data/tempctl_<sim|rig>_<time>.csv` (per tick: T_set, temperatures, r_ff, r, integral, flow targets and
measurements, modes, fault, warnings) and a PNG. `--cold-temp 21.4` runs without the COLD probe (same as `temperature.py set-cold`).

**Tuning.** `KC_NORM = 0.8`, `TI_S = 4.0` are a conservative first guess (probe τ ≈ 3 s, dead time ≈ 1 s assumed). On the
rig, run `step` (first segment is warm-up) and copy the suggested `KC_NORM` / `TI_S` / `SP_TAU_S` to the top of
`temp_control.py`. Gain/span near 1.0 means the mixing model holds; well below 1.0 means large heat loss or flow error.

Simulation (`data/tempctl_sim_example.*`; 40 / 20 °C tanks, hot tank cooling 0.3 °C/min, 2.5 s probe lag, 2 mL tee→probe,
heat loss ≈ 4 %, pump table errors +6 % / −3 %, −12 % when both share the outlet):

| T_set (°C) | Settle ±0.5 °C (s) | Overshoot (°C) | Error, last 30 % (°C) | Without PI |
|---|---|---|---|---|
| 30 (from start) | 8.4 | 0.05 | −0.004 ± 0.022 | −0.33 |
| 34 | 5.2 | 0.08 | +0.006 ± 0.015 | −0.41 |
| 27 | 5.2 | 0.15 | −0.010 ± 0.014 | −0.47 |
| 24 | 5.2 | 0.01 | +0.004 ± 0.017 | |
| 38 (HOT_ONLY: above the MIX range) | 8.0 | 0.42 | +0.33 (= T_hot minus loss) | |

The simulated plant is a model, not a measurement: the real probe lag, transport delay and heat loss still need the `step` run.

## PiTFT demo (pitft_ui.py)

![PiTFT UI](data/pitft_ui_example.png)

**Drag the thermometer to set the temperature.** Put a finger (or the mouse) anywhere on the left column and slide:
the yellow handle follows in 0.5 °C steps over 15–45 °C, the right side shows "set to … ?", and the target is applied
when you let go. The liquid column and the purple marker are the outlet temperature T_mix; they glide up or down as the
rig gets there. The green strip beside the tube is the range both pumps together can mix right now.

Right side: T_mix in big digits, the target, then the status and a progress bar from where T_mix was when the target was set:

| Status | Meaning |
|---|---|
| HEATING ▲ / COOLING ▼ | on the way; how many °C are left |
| REACHED ✓ | T_mix within ±0.5 °C of the target (bar full, green) |
| LIMIT | the target is outside what the rig can mix (beyond the green strip, or above the hot tank) |
| STOPPED | not running, press RUN |
| FAULT | red banner with the reason; the pumps are already off, RESET clears it |

Below: tank temperatures, measured flow per pump (`purge` while a pump starts), total flow and hot share.

| Input | Target temperature | Total flow | Run / stop / reset | Quit |
|---|---|---|---|---|
| Touch / mouse | drag the thermometer | `Q−` `Q+` (20 mL/min) | `RUN` / `STOP` / `RESET` | – |
| PiTFT buttons | GPIO17 +0.5 °C, GPIO22 −0.5 °C | – | GPIO23 | GPIO27 |
| Keyboard (window) | ↑ ↓ | ← → | Space, `r` = reset | `q`, Esc |

```bash
python  pitft_ui.py --sim                 # any PC: simulated rig in a window; `f` opens the MIX probe to show the fault path
python  pitft_ui.py --sim --demo 20       # self-running demo: setpoint 30 → 34 → 27 → 32 → 25 °C, every 20 s
python3 flow_control.py serve             # Pi, terminal 1: pumps
python3 pitft_ui.py --fb                  # Pi, terminal 2: on the PiTFT
python3 pitft_ui.py --fb --demo 30        # same, self-running (dragging the thermometer takes over)
python3 pitft_ui.py --sim --fb            # PiTFT without the rig
```

- `--fb` writes frames straight to the framebuffer (16 or 32 bpp, found by driver name, else `/dev/fb1`), so it works with
  pygame 2 on Bookworm where SDL has no fbcon driver. Give the device to override: `--fb /dev/fb0`.
- Touch is read from `/dev/input/touchscreen` (evdev, no extra package). Handle not following the finger: run with `--touch-debug`,
  then add `--touch-swap` / `--touch-flip-x` / `--touch-flip-y`, or set `touch-swapxy` / `touch-invx` in the PiTFT overlay.
- If the text console is on the PiTFT it draws over the UI; move it to HDMI with `fbcon=map:10` in `/boot/firmware/cmdline.txt`.
- Exit with GPIO27, `q`, Ctrl-C or SIGTERM: the pumps are always stopped first (and the flow process stops them anyway
  2 s after the UI goes silent).
- The temperature loop logs to `data/tempctl_*.csv` while the UI runs, same as `temp_control.py run`.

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
- Simulation mode only needs numpy and matplotlib and also runs on Windows / Mac; `pitft_ui.py` also needs pygame (`pygame-ce`).
- `temperature.py` needs the pigpio daemon (`sudo pigpiod`); the PiTFT buttons use gpiod, so they do not need it.
- `flowsensor_offline.tar.gz` predates the UI and has no pygame or pigpio wheels.

## Simulation model vs measurement

`sim_source.py` assumes ±15 % pump ripple and 0.4 mL per pump stroke. The step runs measured ripple at 7.7 Hz (50 % PWM)
to 17.7 Hz (100 %) on both pumps, i.e. about 0.33–0.40 mL per stroke, and ±8–12 % on the raw pulse flow — close to the
assumptions. The 200 ms FIR leaves ±1–3 % ripple on `q_fir`; the 5-pulse FIR averages over one pump stroke and leaves about the same or less.
