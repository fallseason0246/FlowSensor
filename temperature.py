#!/usr/bin/env python3
"""
temperature.py - temperature subsystem for the ECE 5725 hot/cold mixing rig.

Three PT1000 probes, each read by a MAX31865:
    hot  : Seeed 314010819, 3-wire   (hot tank)
    cold : Seeed 314010819, 3-wire   (cold tank)
    mix  : Auber PL31K25,   2-wire   (outlet, in the brass tee)

The module gives the rest of the project one object to talk to:

    from temperature import TemperatureSensors

    ts = TemperatureSensors(pi=pi)        # pass your pigpio.pi() to share it
    ts.start(rate_hz=10)                  # background sampling thread
    r = ts.latest()                       # newest TempReading
    if r.ok:
        control(r.t_hot, r.t_cold, r.t_mix)
    else:
        stop_pumps(r.fault_reason)        # a fault is latched until cleared
    ts.close()

Back ends
    pigpio  (default) bit-banged SPI on GPIO19/20/21 with CS hot=GPIO5, cold=GPIO6, mix=GPIO4.
            Needs `sudo pigpiod`. No device-tree overlay required.
    spidev  kernel SPI, e.g. SPI6 with cs-gpios overlay (/dev/spidev6.N).
    sim     simulated sensors with fault injection, for testing on a laptop.

Command line
    python3 temperature.py check                 # wiring / config readback
    python3 temperature.py monitor [--log f.csv] # live readings
    python3 temperature.py calibrate-ice         # 0 C ice-point calibration
    python3 temperature.py compare               # all probes in one bath
    python3 temperature.py calibrate-point --ref 19.6   # no ice: one bath + thermometer
    python3 temperature.py calibrate-point              # no thermometer: match probes to their average
    python3 temperature.py selftest              # unit tests (no hardware)
    python3 temperature.py set-cold              # type a fixed cold-water temperature
    python3 temperature.py set-cold --from-mix   # measure it with the MIX probe (cold pump only)
    python3 temperature.py set-cold --clear      # go back to the COLD probe

Fixed cold-water temperature (no COLD probe)
    After `set-cold`, the COLD board is not read at all (GPIO6 is free). T_cold is the
    stored constant; it is saved in temp_cal.json and used by every later run until
    `set-cold --clear`. `--cold-temp X` on any command overrides it for that run only.
    From code: ts.set_cold_temp(21.4) / ts.set_cold_temp(None).
    add --sim to any of them to run without hardware
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

SENSORS = ("hot", "cold", "mix")

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


@dataclass
class TempConfig:
    backend: str = "pigpio"                      # "pigpio" | "spidev" | "sim"

    # pigpio bit-banged SPI pins (BCM). Same pins as SPI6 for a later switch.
    pin_miso: int = 19
    pin_mosi: int = 20
    pin_sclk: int = 21
    pin_cs: Dict[str, int] = field(default_factory=lambda: {"hot": 5, "cold": 6, "mix": 4})
    spi_baud: int = 100_000

    # spidev back end: (bus, device) per sensor, e.g. SPI6 with 3 cs-gpios
    spidev_dev: Dict[str, Tuple[int, int]] = field(
        default_factory=lambda: {"hot": (6, 0), "cold": (6, 1), "mix": (6, 2)})

    wires: Dict[str, int] = field(default_factory=lambda: {"hot": 3, "cold": 2, "mix": 2})
    rref_ohm: float = 10000.0                    # measured value of the board's Rref
    r0_ohm: float = 1000.0                       # PT1000
    filter_50hz: bool = False                    # US mains is 60 Hz

    # Validity and fault handling
    t_min_c: float = -5.0                        # allows ice-point readings
    t_max_c: float = 60.0
    max_step_c: float = 3.0                      # max change between two samples
    bad_to_latch: int = 3                        # consecutive bad samples -> fault
    config_check_every: int = 50                 # re-read config register every N
    mix_plaus_margin_c: float = 1.5              # T_mix must lie within source temps
    ema_alpha: float = 0.5                       # 1.0 = no filtering

    cal_file: str = "temp_cal.json"

    # Fixed cold-water temperature in C. None = use the value saved in the calibration
    # file by `set-cold`; if that is absent too, read the COLD probe.
    cold_fixed_c: Optional[float] = None


# ---------------------------------------------------------------------------
# PT1000 conversion
# ---------------------------------------------------------------------------

CVD_A = 3.9083e-3
CVD_B = -5.775e-7


def rtd_to_celsius(r_ohm: float, r0: float = 1000.0) -> float:
    """Callendar-Van Dusen inverse, accurate for T >= 0 C (fine just below 0)."""
    z = CVD_A * CVD_A - 4.0 * CVD_B * (1.0 - r_ohm / r0)
    if z < 0 or r_ohm <= 0:
        return float("nan")
    return (-CVD_A + math.sqrt(z)) / (2.0 * CVD_B)


def celsius_to_rtd(t_c: float, r0: float = 1000.0) -> float:
    return r0 * (1.0 + CVD_A * t_c + CVD_B * t_c * t_c)


FAULT_BITS = {
    0x80: "RTD high threshold (open probe?)",
    0x40: "RTD low threshold (shorted probe?)",
    0x20: "REFIN- > 0.85*VBIAS",
    0x10: "REFIN- < 0.85*VBIAS (FORCE- open)",
    0x08: "RTDIN- < 0.85*VBIAS (FORCE- open)",
    0x04: "over/under-voltage",
}


def decode_fault(status: int) -> str:
    if not status:
        return ""
    names = [txt for bit, txt in FAULT_BITS.items() if status & bit]
    return "; ".join(names) if names else f"status 0x{status:02X}"


# ---------------------------------------------------------------------------
# SPI back ends (each object = one chip select)
# ---------------------------------------------------------------------------


class PigpioSPI:
    def __init__(self, pi, cfg: TempConfig, cs: int):
        self.pi, self.cs = pi, cs
        rc = pi.bb_spi_open(cs, cfg.pin_miso, cfg.pin_mosi, cfg.pin_sclk, cfg.spi_baud, 1)
        if rc < 0:
            raise IOError(f"bb_spi_open failed for CS GPIO{cs} (rc={rc}). "
                          "Is the pin used by another driver (PiTFT, I2C, UART)?")

    def xfer(self, data):
        count, rx = self.pi.bb_spi_xfer(self.cs, bytes(data))
        if count < 0:
            raise IOError(f"bb_spi_xfer failed (CS GPIO{self.cs}, rc={count})")
        return list(rx)

    def close(self):
        self.pi.bb_spi_close(self.cs)


class SpidevSPI:
    def __init__(self, bus: int, dev: int, baud: int):
        import spidev
        self.spi = spidev.SpiDev()
        self.spi.open(bus, dev)
        self.spi.mode = 1
        self.spi.max_speed_hz = baud

    def xfer(self, data):
        return self.spi.xfer2(list(data))

    def close(self):
        self.spi.close()


class SimSPI:
    """Register-level MAX31865 model, so the driver code is exercised too."""

    def __init__(self, cfg: TempConfig, temp_c: float):
        self.cfg = cfg
        self.temp_c = temp_c
        self.noise_c = 0.02
        self.fault = 0           # fault status to report
        self.bus_dead = False    # MISO stuck: reads return 0xFF
        self.regs = [0] * 8
        import random
        self.rand = random.Random(hash(temp_c) & 0xFFFF)

    def xfer(self, data):
        if self.bus_dead:
            return [0xFF] * len(data)
        addr = data[0]
        if addr & 0x80:                       # write
            reg = addr & 0x7F
            if reg == 0:
                self.regs[0] = data[1] & ~0x02
                if data[1] & 0x02:
                    self.regs[7] = 0
            return [0] * len(data)
        out = [0]
        if addr == 0x00:
            out.append(self.regs[0])
        elif addr == 0x01:
            if self.fault:
                self.regs[7] = self.fault
                code = 0x7FFF if self.fault & 0x80 else 0x0000
            else:
                t = self.temp_c + self.rand.gauss(0, self.noise_c)
                code = int(celsius_to_rtd(t, self.cfg.r0_ohm) / self.cfg.rref_ohm * 32768)
                code = max(0, min(0x7FFF, code))
            word = (code << 1) | (1 if self.fault else 0)
            out += [(word >> 8) & 0xFF, word & 0xFF]
        elif addr == 0x07:
            out.append(self.regs[7])
        else:
            out.append(0)
        return out[:len(data)] + [0] * (len(data) - len(out))

    def close(self):
        pass


# ---------------------------------------------------------------------------
# MAX31865 driver (back-end independent)
# ---------------------------------------------------------------------------


class MAX31865:
    REG_CONFIG, REG_RTD, REG_FAULT = 0x00, 0x01, 0x07

    def __init__(self, spi, wires: int, filter_50hz: bool):
        self.spi = spi
        # D7 VBIAS on, D6 auto conversion, D4 3-wire, D0 50 Hz filter
        self.cfg = 0xC0 | (0x10 if wires == 3 else 0) | (0x01 if filter_50hz else 0)
        self.configure()

    def configure(self):
        self._write(self.REG_CONFIG, self.cfg | 0x02)          # also clears faults

    def _write(self, reg, val):
        self.spi.xfer([0x80 | reg, val])

    def _read(self, reg, n):
        return self.spi.xfer([reg] + [0] * n)[1:]

    def config_ok(self) -> Tuple[bool, int]:
        val = self._read(self.REG_CONFIG, 1)[0]
        return (val & 0xD1) == (self.cfg & 0xD1), val

    def read_raw(self) -> Tuple[int, int]:
        """Return (15-bit RTD code, fault status byte or 0)."""
        msb, lsb = self._read(self.REG_RTD, 2)
        code = ((msb << 8) | lsb) >> 1
        status = 0
        if lsb & 0x01:
            status = self._read(self.REG_FAULT, 1)[0] or 0x01
            self.configure()
        return code, status

    def close(self):
        self.spi.close()


# ---------------------------------------------------------------------------
# Readings
# ---------------------------------------------------------------------------


@dataclass
class TempReading:
    timestamp: float                 # time.monotonic() of the sample
    t: Dict[str, float]              # filtered temperature, C (nan if invalid)
    t_raw: Dict[str, float]          # unfiltered, calibrated temperature, C
    r: Dict[str, float]              # calibrated resistance, ohm
    valid: Dict[str, bool]           # this sample passed all checks
    faults: Dict[str, str]           # this sample's problem, "" if none
    fault_latched: bool              # a sensor has failed bad_to_latch times
    fault_reason: str
    mix_plausible: bool              # T_mix within the source temperatures

    @property
    def t_hot(self): return self.t["hot"]

    @property
    def t_cold(self): return self.t["cold"]

    @property
    def t_mix(self): return self.t["mix"]

    @property
    def ok(self) -> bool:
        """All three sensors valid and nothing latched: safe to control."""
        return not self.fault_latched and all(self.valid.values())

    @property
    def age_s(self) -> float:
        return time.monotonic() - self.timestamp

    def as_row(self) -> dict:
        row = {"t_s": round(self.timestamp, 3)}
        for k in SENSORS:
            row[f"T_{k}"] = _fmt(self.t[k])
            row[f"T_{k}_raw"] = _fmt(self.t_raw[k])
            row[f"R_{k}"] = _fmt(self.r[k], 2)
            row[f"fault_{k}"] = self.faults[k]
        row["latched"] = int(self.fault_latched)
        row["mix_plausible"] = int(self.mix_plausible)
        return row


def _fmt(x, nd=3):
    return "" if x is None or (isinstance(x, float) and math.isnan(x)) else round(x, nd)


# ---------------------------------------------------------------------------
# Main class
# ---------------------------------------------------------------------------


class TemperatureSensors:
    def __init__(self, cfg: Optional[TempConfig] = None, pi=None, sim_temps=None):
        self.cfg = cfg or TempConfig()
        self.cal = self._load_cal()
        if self.cfg.cold_fixed_c is not None:            # per-run override
            self.cal["cold_fixed_c"] = float(self.cfg.cold_fixed_c)
        self.cold_fixed: Optional[float] = self.cal.get("cold_fixed_c")
        # probes that are actually read
        self.measured = tuple(k for k in SENSORS if not (k == "cold" and self.cold_fixed is not None))
        self._own_pi = False
        self._pi = None
        self.sim: Dict[str, SimSPI] = {}
        self.dev: Dict[str, MAX31865] = {}

        if self.cfg.backend == "pigpio":
            if pi is None:
                import pigpio
                pi = pigpio.pi()
                if not pi.connected:
                    raise RuntimeError("Cannot connect to pigpiod. Run: sudo pigpiod")
                self._own_pi = True
            self._pi = pi
            for k in self.measured:
                spi = PigpioSPI(pi, self.cfg, self.cfg.pin_cs[k])
                self.dev[k] = MAX31865(spi, self.cfg.wires[k], self.cfg.filter_50hz)
        elif self.cfg.backend == "spidev":
            for k in self.measured:
                bus, d = self.cfg.spidev_dev[k]
                spi = SpidevSPI(bus, d, self.cfg.spi_baud)
                self.dev[k] = MAX31865(spi, self.cfg.wires[k], self.cfg.filter_50hz)
        elif self.cfg.backend == "sim":
            temps = sim_temps or {"hot": 37.0, "cold": 20.0, "mix": 28.0}
            for k in self.measured:
                self.sim[k] = SimSPI(self.cfg, temps[k])
                self.dev[k] = MAX31865(self.sim[k], self.cfg.wires[k], self.cfg.filter_50hz)
        else:
            raise ValueError(f"unknown backend {self.cfg.backend!r}")

        self._lock = threading.Lock()
        self._latest: Optional[TempReading] = None
        self._ema = {k: None for k in SENSORS}
        self._last_raw = {k: None for k in SENSORS}
        self._bad = {k: 0 for k in SENSORS}
        self._latched = False
        self._latched_reason = ""
        self._n = 0
        self._thread = None
        self._stop_evt = threading.Event()
        time.sleep(0.1 if self.cfg.backend != "sim" else 0)   # first conversions

    # ---- calibration ----------------------------------------------------

    def _load_cal(self) -> dict:
        cal = {"r_scale": {k: 1.0 for k in SENSORS}, "offset_c": {k: 0.0 for k in SENSORS},
               "cold_fixed_c": None}
        path = self.cfg.cal_file
        if path and os.path.exists(path):
            with open(path) as fh:
                data = json.load(fh)
            for key in ("r_scale", "offset_c"):
                cal[key].update({k: float(v) for k, v in data.get(key, {}).items() if k in SENSORS})
            if data.get("cold_fixed_c") is not None:
                cal["cold_fixed_c"] = float(data["cold_fixed_c"])
        return cal

    def save_cal(self):
        if not self.cfg.cal_file:
            return
        with open(self.cfg.cal_file, "w") as fh:
            json.dump(self.cal, fh, indent=2)

    def set_cold_temp(self, t_c: Optional[float], save: bool = True):
        """Use a fixed cold-water temperature (C), or None to read the COLD probe again.

        Switching between fixed and probe mode changes which boards are opened, so it
        takes effect for a new TemperatureSensors object; changing the fixed value
        itself takes effect at the next sample.
        """
        if t_c is not None:
            t_c = float(t_c)
            if not (self.cfg.t_min_c <= t_c <= self.cfg.t_max_c):
                raise ValueError(f"cold temperature {t_c} C outside {self.cfg.t_min_c}..{self.cfg.t_max_c} C")
        self.cal["cold_fixed_c"] = t_c
        if save:
            self.save_cal()
        if (t_c is None) != (self.cold_fixed is None):
            self.cold_fixed = t_c
            return "restart"                 # mode changed: create a new object to apply
        self.cold_fixed = t_c
        return "ok"

    # ---- sampling -------------------------------------------------------

    def read_once(self) -> TempReading:
        """Take one sample of all three sensors, update filters and faults."""
        cfg = self.cfg
        self._n += 1
        t_raw, t_f, r_out, valid, faults = {}, {}, {}, {}, {}
        if "cold" not in self.measured:                 # fixed cold-water temperature
            tc = self.cold_fixed
            t_raw["cold"] = t_f["cold"] = tc
            r_out["cold"] = celsius_to_rtd(tc, cfg.r0_ohm)
            valid["cold"], faults["cold"] = True, ""
        for k in self.measured:
            dev = self.dev[k]
            fault = ""
            try:
                if cfg.config_check_every and self._n % cfg.config_check_every == 0:
                    ok, val = dev.config_ok()
                    if not ok:
                        fault = f"config readback 0x{val:02X} (bus or power problem)"
                        dev.configure()
                code, status = dev.read_raw()
                if status:
                    fault = decode_fault(status)
                elif code in (0x0000, 0x7FFF):
                    fault = f"RTD code 0x{code:04X} (bus stuck or probe open/short)"
            except Exception as e:                      # SPI/IO error
                code, fault = 0, f"SPI error: {e}"

            r = code * cfg.rref_ohm / 32768.0 * self.cal["r_scale"][k]
            t = rtd_to_celsius(r, cfg.r0_ohm) + self.cal["offset_c"][k]
            if not fault:
                if math.isnan(t) or not (cfg.t_min_c <= t <= cfg.t_max_c):
                    fault = f"out of range ({t:.1f} C)"
                elif self._last_raw[k] is not None and abs(t - self._last_raw[k]) > cfg.max_step_c:
                    fault = f"jump {self._last_raw[k]:.1f}->{t:.1f} C"

            ok = not fault
            if ok:
                self._last_raw[k] = t
                prev = self._ema[k]
                self._ema[k] = t if prev is None else prev + cfg.ema_alpha * (t - prev)
                self._bad[k] = 0
            else:
                self._bad[k] += 1
                if self._bad[k] >= cfg.bad_to_latch and not self._latched:
                    self._latched = True
                    self._latched_reason = f"{k}: {fault}"
            t_raw[k] = t if ok else float("nan")
            t_f[k] = self._ema[k] if ok and self._ema[k] is not None else float("nan")
            r_out[k], valid[k], faults[k] = r, ok, fault

        th, tc, tm = t_f["hot"], t_f["cold"], t_f["mix"]
        if all(valid.values()):
            lo, hi = min(th, tc), max(th, tc)
            m = cfg.mix_plaus_margin_c
            mix_plaus = lo - m <= tm <= hi + m
        else:
            mix_plaus = False

        reading = TempReading(time.monotonic(), t_f, t_raw, r_out, valid, faults,
                              self._latched, self._latched_reason, mix_plaus)
        with self._lock:
            self._latest = reading
        return reading

    def read_temps(self) -> Tuple[float, float, float, bool]:
        """Simple interface: (T_hot, T_cold, T_mix, ok)."""
        r = self.read_once()
        return r.t_hot, r.t_cold, r.t_mix, r.ok

    def latest(self) -> Optional[TempReading]:
        with self._lock:
            return self._latest

    def clear_faults(self):
        """Clear the latched fault (call after the cause is fixed)."""
        self._latched = False
        self._latched_reason = ""
        self._bad = {k: 0 for k in SENSORS}
        for d in self.dev.values():
            d.configure()

    # ---- background thread ---------------------------------------------

    def start(self, rate_hz: float = 10.0):
        if self._thread:
            return
        period = 1.0 / rate_hz
        self._stop_evt.clear()

        def loop():
            nxt = time.monotonic()
            while not self._stop_evt.is_set():
                self.read_once()
                nxt += period
                self._stop_evt.wait(max(0.0, nxt - time.monotonic()))

        self._thread = threading.Thread(target=loop, name="temperature", daemon=True)
        self._thread.start()

    def stop(self):
        if self._thread:
            self._stop_evt.set()
            self._thread.join(timeout=2)
            self._thread = None

    def close(self):
        self.stop()
        for d in self.dev.values():
            try:
                d.close()
            except Exception:
                pass
        if self._own_pi and self._pi is not None:
            self._pi.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


# ---------------------------------------------------------------------------
# Command line tools
# ---------------------------------------------------------------------------


def _make(args) -> TemperatureSensors:
    cfg = TempConfig(backend="sim" if args.sim else args.backend)
    if args.rref:
        cfg.rref_ohm = args.rref
    if args.cal:
        cfg.cal_file = args.cal
    if getattr(args, "cold_temp", None) is not None:
        cfg.cold_fixed_c = args.cold_temp
    temps = None
    if args.sim and args.cmd in ("calibrate-ice",):
        temps = {"hot": 0.3, "cold": -0.2, "mix": 0.5}     # imperfect probes in ice
    if args.sim and args.cmd == "compare":
        temps = {"hot": 30.2, "cold": 29.9, "mix": 30.4}
    return TemperatureSensors(cfg, sim_temps=temps)


def cmd_check(ts: TemperatureSensors):
    print(f"backend={ts.cfg.backend}  Rref={ts.cfg.rref_ohm} ohm  cal={ts.cal}")
    if ts.cold_fixed is not None:
        print(f"  cold fixed at {ts.cold_fixed:.2f} C (COLD board not read)")
    all_ok = True
    for k in ts.measured:
        ok, val = ts.dev[k].config_ok()
        code, status = ts.dev[k].read_raw()
        r = code * ts.cfg.rref_ohm / 32768.0
        t = rtd_to_celsius(r, ts.cfg.r0_ohm)
        msg = "OK" if ok and not status else "PROBLEM"
        all_ok &= msg == "OK"
        print(f"  {k:4s} {ts.cfg.wires[k]}-wire  config=0x{val:02X} "
              f"{'ok' if ok else 'MISMATCH'}  code={code:5d}  R={r:8.2f} ohm  "
              f"T={t:6.2f} C  {decode_fault(status) or ''}  -> {msg}")
        if 0 < r < 200:
            print("       R is about 1/10 of expected: board Rref may be 430 ohm "
                  "(PT100 version). Measure it and set --rref.")
    print("All sensors OK" if all_ok else "Fix the PROBLEM lines first.")


def cmd_monitor(ts: TemperatureSensors, rate: float, duration: float, log: Optional[str]):
    writer, fh = None, None
    if log:
        fh = open(log, "w", newline="")
        writer = None
    if ts.cold_fixed is not None:
        print(f"T_cold fixed at {ts.cold_fixed:.2f} C (set-cold). COLD probe not read.")
    print(f"{'t[s]':>7} {'T_hot':>7} {'T_cold':>7} {'T_mix':>7}  status")
    t0 = time.monotonic()
    nxt = t0
    try:
        while duration <= 0 or time.monotonic() - t0 < duration:
            r = ts.read_once()
            status = "OK" if r.ok else ("LATCHED: " + r.fault_reason if r.fault_latched
                                         else "; ".join(f"{k}: {v}" for k, v in r.faults.items() if v))
            if r.ok and not r.mix_plausible:
                status = "OK (T_mix outside source temps)"
            print(f"{r.timestamp - t0:7.1f} {_fmt(r.t_hot, 2)!s:>7} {_fmt(r.t_cold, 2)!s:>7} "
                  f"{_fmt(r.t_mix, 2)!s:>7}  {status}")
            if fh:
                row = r.as_row()
                row["t_s"] = round(r.timestamp - t0, 3)
                row["unix_s"] = round(time.time(), 3)   # wall clock, to align with flow logs
                if writer is None:
                    writer = csv.DictWriter(fh, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                fh.flush()
            nxt += 1.0 / rate
            time.sleep(max(0.0, nxt - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        if fh:
            fh.close()
            print(f"saved {log}")


def _collect(ts: TemperatureSensors, seconds: float, rate: float = 5.0):
    """Average calibrated-free resistance per sensor over a window."""
    saved = ts.cal
    ts.cal = {"r_scale": {k: 1.0 for k in SENSORS}, "offset_c": {k: 0.0 for k in SENSORS}}
    rs = {k: [] for k in ts.measured}
    n = int(seconds * rate)
    try:
        for i in range(n):
            r = ts.read_once()
            for k in ts.measured:
                if r.valid[k]:
                    rs[k].append(r.r[k])
            if i % int(rate) == 0:
                print(f"  {i / rate:5.0f}/{seconds:.0f} s  " +
                      "  ".join(f"{k}={r.r[k]:.2f}" for k in ts.measured))
            if ts.cfg.backend != "sim":
                time.sleep(1.0 / rate)
    finally:
        ts.cal = saved
    out = {}
    for k, v in rs.items():
        if len(v) < 3:
            out[k] = (float("nan"), float("nan"))
        else:
            mean = sum(v) / len(v)
            sd = math.sqrt(sum((x - mean) ** 2 for x in v) / (len(v) - 1))
            out[k] = (mean, sd)
    return out


def cmd_calibrate_ice(ts: TemperatureSensors, seconds: float):
    print("Ice-point calibration. All probes in stirred crushed ice with a little water,")
    print("tips in the middle, not touching the cup. Wait 2 minutes before starting.")
    if ts.cfg.backend != "sim":
        input("Press Enter to start collecting... ")
    stats = _collect(ts, seconds)
    print("\nsensor   R_mean(ohm)  R_std   T_uncal(C)   new r_scale")
    for k in ts.measured:
        mean, sd = stats[k]
        if math.isnan(mean):
            print(f"  {k:5s} no valid data, scale unchanged")
            continue
        scale = ts.cfg.r0_ohm / mean
        print(f"  {k:5s} {mean:11.3f} {sd:7.3f} {rtd_to_celsius(mean):10.3f}   {scale:.6f}")
        if abs(scale - 1) > 0.02:
            print(f"        {k}: correction > 2 % - check Rref, wiring or ice bath")
        if sd > 0.5:
            print(f"        {k}: noisy (std {sd:.2f} ohm) - check wiring")
        ts.cal["r_scale"][k] = scale
        ts.cal["offset_c"][k] = 0.0
    ts.save_cal()
    print(f"\nSaved {ts.cfg.cal_file}. It is loaded automatically next time.")


def cmd_calibrate_point(ts: TemperatureSensors, seconds: float, ref: Optional[float]):
    """One-point gain calibration in a stirred water bath (no ice needed).

    ref given : every probe is scaled to read `ref` (e.g. a thermometer reading).
    ref None  : probes are scaled to agree with their own average (relative match:
                the probes agree with each other; absolute accuracy unknown).
    """
    print("One-point calibration. All probes in the same stirred water bath,")
    print("tips together in the middle. Wait 1 minute before starting.")
    if ref is not None:
        print(f"Reference temperature: {ref:.2f} C (put the thermometer next to the probes).")
    if ts.cfg.backend != "sim":
        input("Press Enter to start collecting... ")
    stats = _collect(ts, seconds)
    raw_t = {k: rtd_to_celsius(m) for k, (m, sd) in stats.items() if not math.isnan(m)}
    if not raw_t:
        print("No valid data - nothing saved.")
        return
    target = ref if ref is not None else sum(raw_t.values()) / len(raw_t)
    r_target = celsius_to_rtd(target, ts.cfg.r0_ohm)
    print(f"\ntarget {target:.3f} C  (PT1000 {r_target:.2f} ohm)")
    print("sensor   R_mean(ohm)  R_std   T_uncal(C)   new r_scale")
    for k in ts.measured:
        mean, sd = stats[k]
        if math.isnan(mean):
            print(f"  {k:5s} no valid data, scale unchanged")
            continue
        scale = r_target / mean
        print(f"  {k:5s} {mean:11.3f} {sd:7.3f} {raw_t[k]:10.3f}   {scale:.6f}")
        if abs(scale - 1) > 0.02:
            print(f"        {k}: correction > 2 % - check Rref setting, wiring or the bath")
        if sd > 0.5:
            print(f"        {k}: noisy (std {sd:.2f} ohm) - check wiring")
        ts.cal["r_scale"][k] = scale
        ts.cal["offset_c"][k] = 0.0
    ts.save_cal()
    print(f"\nSaved {ts.cfg.cal_file}. It is loaded automatically next time.")


def cmd_compare(ts: TemperatureSensors, seconds: float):
    print(f"Put the probes ({', '.join(ts.measured)}) in the same stirred water bath (20-40 C).")
    if ts.cfg.backend != "sim":
        input("Press Enter to start... ")
    vals = {k: [] for k in ts.measured}
    n = int(seconds * 5)
    for _ in range(n):
        r = ts.read_once()
        for k in ts.measured:
            if r.valid[k]:
                vals[k].append(r.t_raw[k])
        if ts.cfg.backend != "sim":
            time.sleep(0.2)
    means = {k: (sum(v) / len(v) if v else float("nan")) for k, v in vals.items()}
    ref = sum(means.values()) / len(means)
    print("\nsensor  mean(C)  diff from average")
    for k in ts.measured:
        d = means[k] - ref
        flag = "" if abs(d) < 0.3 else "  <- larger than 0.3 C"
        print(f"  {k:5s} {means[k]:7.3f}  {d:+.3f}{flag}")


def cmd_set_cold(ts: TemperatureSensors, value: Optional[float], from_mix: bool,
                 clear: bool, seconds: float):
    if clear:
        ts.set_cold_temp(None)
        print(f"Cleared. The COLD probe is read again. Saved {ts.cfg.cal_file}.")
        return
    if from_mix:
        print("Measuring cold-water temperature with the MIX probe.")
        print("Run ONLY the cold pump (hot pump off) for 30 s first, keep it running.")
        if ts.cfg.backend != "sim":
            input("Press Enter when the MIX reading is steady... ")
        vals = []
        for i in range(int(seconds * 5)):
            r = ts.read_once()
            if r.valid["mix"]:
                vals.append(r.t_raw["mix"])
            if i % 5 == 0:
                print(f"  {i / 5:4.0f}/{seconds:.0f} s  T_mix={_fmt(r.t_raw['mix'], 2)}")
            if ts.cfg.backend != "sim":
                time.sleep(0.2)
        if len(vals) < 3:
            print("No valid MIX data - nothing saved.")
            return
        value = sum(vals) / len(vals)
        spread = max(vals) - min(vals)
        print(f"  mean {value:.2f} C, spread {spread:.2f} C")
        if spread > 0.5:
            print("  spread > 0.5 C: the outlet was not steady, consider repeating.")
    while value is None:
        prev = ts.cal.get("cold_fixed_c")
        hint = f" [Enter = keep {prev:.2f}]" if prev is not None else ""
        txt = input(f"Cold-water temperature in C{hint}: ").strip()
        if not txt and prev is not None:
            value = prev
            break
        try:
            value = float(txt)
        except ValueError:
            print("  Type a number, e.g. 21.5")
            continue
        if not (0.0 <= value <= 40.0):
            print("  Cold water should be 0-40 C. Try again.")
            value = None
    try:
        ts.set_cold_temp(round(value, 2))
    except ValueError as e:
        print(f"  {e}. Nothing saved.")
        return
    print(f"T_cold fixed at {value:.2f} C. Saved {ts.cfg.cal_file}; used by every run "
          f"until `set-cold --clear`.")


# ---------------------------------------------------------------------------
# Self test (no hardware)
# ---------------------------------------------------------------------------


def selftest():
    import tempfile
    ok = True

    def check(name, cond):
        nonlocal ok
        print(f"  [{'PASS' if cond else 'FAIL'}] {name}")
        ok &= bool(cond)

    print("Conversion")
    for t in (0.0, 20.0, 37.5, 60.0):
        check(f"CVD round trip at {t} C", abs(rtd_to_celsius(celsius_to_rtd(t)) - t) < 1e-6)
    check("PT1000 at 0 C is 1000 ohm", abs(celsius_to_rtd(0) - 1000.0) < 1e-9)

    tmpdir = tempfile.mkdtemp()
    cfg = TempConfig(backend="sim", cal_file=os.path.join(tmpdir, "cal.json"))

    print("Normal operation")
    ts = TemperatureSensors(cfg, sim_temps={"hot": 37.0, "cold": 20.0, "mix": 28.0})
    for _ in range(20):
        r = ts.read_once()
    check("all valid", r.ok)
    check("T_hot ~ 37 C", abs(r.t_hot - 37.0) < 0.2)
    check("T_mix plausible", r.mix_plausible)
    th, tc, tm, good = ts.read_temps()
    check("read_temps() tuple", good and abs(tc - 20.0) < 0.2)
    check("3-wire bit set for hot", ts.dev["hot"].cfg & 0x10)
    check("2-wire for mix", not ts.dev["mix"].cfg & 0x10)

    print("Fault handling")
    ts.sim["mix"].fault = 0x80                      # open probe
    r1 = ts.read_once()
    check("single fault -> not valid, not latched", not r1.valid["mix"] and not r1.fault_latched)
    for _ in range(2):
        r = ts.read_once()
    check("3 faults -> latched", r.fault_latched and "mix" in r.fault_reason)
    check("fault text decoded", "open" in r.fault_reason)
    ts.sim["mix"].fault = 0
    r = ts.read_once()
    check("still latched after recovery", r.fault_latched and not r.ok)
    ts.clear_faults()
    r = ts.read_once()
    check("cleared after clear_faults()", r.ok)

    ts.sim["hot"].bus_dead = True
    for _ in range(3):
        r = ts.read_once()
    check("dead bus detected", r.fault_latched and "hot" in r.fault_reason)
    ts.sim["hot"].bus_dead = False
    ts.clear_faults()
    for _ in range(3):
        ts.read_once()

    ts.sim["cold"].temp_c = 75.0
    r = ts.read_once()
    check("out-of-range rejected", not r.valid["cold"])
    ts.sim["cold"].temp_c = 20.0
    ts.clear_faults()
    for _ in range(3):
        ts.read_once()

    ts.sim["mix"].temp_c = 45.0                     # above hot source
    for _ in range(30):
        r = ts.read_once()
    check("jump filter then plausibility flag", r.valid["mix"] is False or not r.mix_plausible)
    ts.close()

    print("Calibration file")
    ts = TemperatureSensors(cfg, sim_temps={"hot": 0.3, "cold": -0.2, "mix": 0.5})
    stats = _collect(ts, 4, rate=5)
    for k in SENSORS:
        ts.cal["r_scale"][k] = 1000.0 / stats[k][0]
    ts.save_cal()
    ts.close()
    ts = TemperatureSensors(cfg, sim_temps={"hot": 0.3, "cold": -0.2, "mix": 0.5})
    for _ in range(10):
        r = ts.read_once()
    check("after ice calibration all read ~0 C",
          all(abs(r.t_raw[k]) < 0.1 for k in SENSORS))
    ts.close()

    print("Fixed cold temperature")
    cfg2 = TempConfig(backend="sim", cal_file=os.path.join(tmpdir, "cal2.json"))
    ts = TemperatureSensors(cfg2)
    ts.set_cold_temp(21.4)
    ts.close()
    ts = TemperatureSensors(cfg2, sim_temps={"hot": 37.0, "mix": 28.0})
    check("cold board not opened", "cold" not in ts.dev and ts.measured == ("hot", "mix"))
    for _ in range(10):
        r = ts.read_once()
    check("T_cold = fixed 21.4 C", r.t_cold == 21.4 and r.valid["cold"])
    check("ok and plausible with fixed cold", r.ok and r.mix_plausible)
    th, tc, tm, good = ts.read_temps()
    check("read_temps() returns fixed cold", good and tc == 21.4)
    ts.set_cold_temp(19.0)
    check("new fixed value used at next sample", ts.read_once().t_cold == 19.0)
    check("switching back needs a new object", ts.set_cold_temp(None) == "restart")
    ts.close()
    ts = TemperatureSensors(cfg2)
    check("cleared -> COLD probe read again", "cold" in ts.measured)
    ts.close()
    ts = TemperatureSensors(TempConfig(backend="sim", cal_file="", cold_fixed_c=18.0))
    check("cold_fixed_c in TempConfig overrides", ts.read_once().t_cold == 18.0)
    ts.close()

    print("Background thread")
    ts = TemperatureSensors(TempConfig(backend="sim", cal_file=""))
    ts.start(rate_hz=50)
    time.sleep(0.3)
    r = ts.latest()
    check("latest() fresh", r is not None and r.age_s < 0.1)
    ts.close()

    print("\nALL PASSED" if ok else "\nSOME TESTS FAILED")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["check", "monitor", "calibrate-ice", "calibrate-point", "compare",
                                        "set-cold", "selftest"])
    ap.add_argument("--sim", action="store_true", help="simulated sensors")
    ap.add_argument("--backend", default="pigpio", choices=["pigpio", "spidev"])
    ap.add_argument("--rref", type=float, help="measured Rref in ohm (default 4300)")
    ap.add_argument("--cal", help="calibration file (default temp_cal.json)")
    ap.add_argument("--rate", type=float, default=2.0, help="monitor rate in Hz")
    ap.add_argument("--duration", type=float, default=0, help="seconds, 0 = until Ctrl+C")
    ap.add_argument("--log", help="monitor: save readings to this CSV")
    ap.add_argument("--cold-temp", type=float,
                    help="use this fixed cold-water temperature (C) for this run only")
    ap.add_argument("--value", type=float, help="set-cold: temperature in C (skip the prompt)")
    ap.add_argument("--from-mix", action="store_true",
                    help="set-cold: measure it with the MIX probe while only the cold pump runs")
    ap.add_argument("--clear", action="store_true", help="set-cold: go back to the COLD probe")
    ap.add_argument("--ref", type=float,
                    help="calibrate-point: thermometer reading in C (omit = match probes to their average)")
    args = ap.parse_args()

    if args.cmd == "selftest":
        sys.exit(selftest())

    ts = _make(args)
    try:
        if args.cmd == "check":
            cmd_check(ts)
        elif args.cmd == "monitor":
            cmd_monitor(ts, args.rate, args.duration, args.log)
        elif args.cmd == "calibrate-ice":
            cmd_calibrate_ice(ts, args.duration or 60)
        elif args.cmd == "compare":
            cmd_compare(ts, args.duration or 30)
        elif args.cmd == "calibrate-point":
            cmd_calibrate_point(ts, args.duration or 60, args.ref)
        elif args.cmd == "set-cold":
            cmd_set_cold(ts, args.value, args.from_mix, args.clear, args.duration or 20)
    finally:
        ts.close()


if __name__ == "__main__":
    main()
