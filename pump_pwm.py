"""
pump_pwm.py - pump drive through the Pi's hardware PWM (sysfs).

    pwm = PumpPwm(channel=0)        # channel 0 = GPIO12 (cold pump), 1 = GPIO13 (hot pump)
    pwm.set_duty(55.0)              # percent, 0-100
    pwm.close()                     # duty 0, output disabled

Needs in /boot/firmware/config.txt:  dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
The PWM keeps running at the last duty if the program dies without close(): callers must
close() on every exit path (flow_control.py does, plus a watchdog).
"""

import os
import sys
import time
from pathlib import Path

PWM_HZ = 20000


class PumpPwm:
    def __init__(self, channel: int, chip: int = 0, freq_hz: float = PWM_HZ):
        self.channel = channel
        self.base = Path(f"/sys/class/pwm/pwmchip{chip}")
        self.ch = self.base / f"pwm{channel}"
        if not self.base.exists():
            sys.exit(f"{self.base} not found. Add this line to /boot/firmware/config.txt\n"
                     f"  dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4\nthen reboot")
        if not self.ch.exists():
            (self.base / "export").write_text(str(channel))
        # after export, udev needs a moment to make the files writable by the gpio group
        deadline = time.monotonic() + 2.0
        while not all(os.access(self.ch / f, os.W_OK) for f in ("period", "duty_cycle", "enable")):
            if time.monotonic() > deadline:
                sys.exit(f"No write access to {self.ch}: add the user to the gpio group, or run with sudo")
            time.sleep(0.02)
        self.period = int(round(1e9 / freq_hz))
        if int((self.ch / "period").read_text()) > 0:
            self._w("duty_cycle", 0)          # zero duty first so the new period is never below the old duty
        self._w("period", self.period)
        self._w("duty_cycle", 0)
        self._w("enable", 1)
        self._duty_fd = os.open(self.ch / "duty_cycle", os.O_WRONLY)   # kept open: one write per change
        self._last_ns = 0
        self.duty = 0.0

    def _w(self, name, val):
        (self.ch / name).write_text(str(val))

    def set_duty(self, pct: float) -> None:
        """Duty in percent (clamped to 0-100). Writes only when the value actually changes."""
        pct = min(max(pct, 0.0), 100.0)
        ns = int(self.period * pct / 100)
        if ns != self._last_ns:
            os.pwrite(self._duty_fd, str(ns).encode(), 0)
            self._last_ns = ns
        self.duty = pct

    def close(self) -> None:
        """Duty 0 and output disabled. Safe to call more than once."""
        try:
            if self._duty_fd is not None:
                os.pwrite(self._duty_fd, b"0", 0)
                os.close(self._duty_fd)
                self._duty_fd = None
            self._w("enable", 0)
        except (OSError, AttributeError):
            pass
        self.duty = 0.0


SysfsPwm = PumpPwm      # old name used by step_response.py
