#!/usr/bin/env python3
"""
pitft_ui.py - PiTFT (320x240) demo UI for the mixing rig: drag a thermometer to set the temperature.

Left: a thermometer, 15-45 C. Drag the yellow handle up or down (touch or mouse) to set the target;
it applies when you let go. The liquid column and the purple marker show the outlet temperature
T_mix and rise / fall towards the target as the rig gets there. The green strip next to the tube is
the range both pumps together can mix at the current tank temperatures and total flow.
Right: the outlet temperature in big digits, the target, the status (HEATING / COOLING with how far
to go, REACHED within +-0.5 C, LIMIT if the target is out of reach, STOPPED, FAULT), progress from
where the temperature was when the target was set, and the hot / cold tanks and flows.

The temperature loop (temp_control.TempController, 5 Hz) runs in this process; the pumps belong to
the flow process (python3 flow_control.py serve).

    touch / mouse      drag the thermometer = target temperature (0.5 C steps, set on release)
                       [Q-] [Q+] total flow   [RUN] / [STOP] / [RESET]
    PiTFT buttons      GPIO17 target +0.5 C   GPIO22 target -0.5 C   GPIO23 run / stop / reset   GPIO27 quit
    keyboard (window)  Up / Down target, Left / Right flow, Space run / stop / reset, r reset,
                       f open MIX probe (--sim only, shows the fault path), q / Esc quit

Usage
    python  pitft_ui.py --sim                       # any PC: simulated rig in a window (x2 size)
    python  pitft_ui.py --sim --demo 20             # self-running demo: target changes every 20 s
    python3 flow_control.py serve                   # Pi, terminal 1: flow process (pumps)
    python3 pitft_ui.py --fb                        # Pi, terminal 2: draw on the PiTFT framebuffer,
                                                    #   touch from /dev/input/touchscreen, buttons via gpiod
    python3 pitft_ui.py --fb --demo 30              # same, self-running demo on the real rig
    python3 pitft_ui.py --sim --fb                  # Pi without the rig: simulated rig on the PiTFT

Output
    window      default (PC, or the Pi desktop / HDMI); --scale N
    --fb [DEV]  write the frame straight to a Linux framebuffer (16 or 32 bpp). No DEV: the first
                framebuffer whose driver looks like a PiTFT, else /dev/fb1. SDL is not used for display,
                so this works with pygame 2 on Bookworm (no fbcon driver there).
    --headless  draw only; with --duration and --screenshot for tests
Touch on the framebuffer is read raw from evdev (no extra package). If the handle does not follow your
finger, run with --touch-debug, then fix it with --touch-swap / --touch-flip-x / --touch-flip-y (or with
the touch-swapxy / touch-invx / touch-invy parameters of the PiTFT overlay in config.txt).
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import struct
import sys
import time
from typing import List, Optional, Tuple

W, H = 320, 240
BUTTON_PINS = {17: "up", 22: "down", 23: "run", 27: "quit"}    # PiTFT 2.8" side buttons, active low
DEMO_SETPOINTS = (30.0, 34.0, 27.0, 32.0, 25.0)
SCALE_LO, SCALE_HI = 15.0, 45.0      # thermometer range, C
SET_STEP_C = 0.5                     # drag snaps to this; buttons / keys step by it
REACHED_C = 0.5                      # |T_mix - target| within this = REACHED
FLOW_STEP = 20.0

# colors
BG = (14, 17, 22)
PANEL = (28, 33, 41)
LINE = (55, 62, 74)
TEXT = (230, 233, 238)
DIM = (140, 148, 160)
HOT = (240, 90, 80)
COLD = (80, 160, 255)
MIX = (196, 160, 255)
SET = (255, 205, 70)
WARN = (255, 170, 40)
OKC = (60, 190, 110)
REACH = (60, 150, 95)
MODE_COLORS = {"IDLE": (90, 98, 110), "MIX": (40, 170, 90), "COLD_ONLY": (50, 120, 220),
               "HOT_ONLY": (220, 120, 40), "FAULT": (210, 45, 45)}


def _nan(x) -> bool:
    return x is None or (isinstance(x, float) and math.isnan(x))


# ======================================================================
# Inputs
# ======================================================================
class PiTFTButtons:
    """The four PiTFT side buttons through libgpiod v2 (falling edge, pull-up, 30 ms debounce)."""

    def __init__(self, chip: str = "/dev/gpiochip0", pins=BUTTON_PINS):
        import gpiod
        from datetime import timedelta
        from gpiod.line import Bias, Direction, Edge
        self.pins = dict(pins)
        self._td0 = timedelta(0)
        self.req = gpiod.request_lines(
            chip, consumer="pitft-ui",
            config={tuple(self.pins): gpiod.LineSettings(
                direction=Direction.INPUT, edge_detection=Edge.FALLING, bias=Bias.PULL_UP,
                debounce_period=timedelta(milliseconds=30))})

    def poll(self) -> List[str]:
        out = []
        while self.req.wait_edge_events(self._td0):
            out.extend(self.pins[ev.line_offset] for ev in self.req.read_edge_events())
        return out

    def close(self) -> None:
        self.req.release()


class EvdevTouch:
    """Raw evdev reader for the PiTFT resistive touchscreen (stmpe-ts).
    poll() returns pointer events ("down" | "move" | "up", (x, y)) in screen pixels."""
    EV_SYN, EV_KEY, EV_ABS = 0, 1, 3
    BTN_TOUCH, ABS_X, ABS_Y, ABS_PRESSURE = 330, 0, 1, 24
    FMT = "llHHi"

    def __init__(self, dev: str, swap: bool = False, flip_x: bool = False, flip_y: bool = False,
                 debug: bool = False):
        self.fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        self.size = struct.calcsize(self.FMT)
        self.swap, self.flip_x, self.flip_y, self.debug = swap, flip_x, flip_y, debug
        self.rng = {self.ABS_X: self._absinfo(self.ABS_X, (0, 4095)),
                    self.ABS_Y: self._absinfo(self.ABS_Y, (0, 4095))}
        self.raw = {self.ABS_X: 0, self.ABS_Y: 0}
        self.down = False
        self.moved = False
        self.pending_down = self.pending_up = False
        self.last = (0, 0)
        if debug:
            print(f"touch {dev}: x range {self.rng[self.ABS_X]}, y range {self.rng[self.ABS_Y]}")

    def _absinfo(self, code: int, default: Tuple[int, int]) -> Tuple[int, int]:
        try:
            import fcntl
            buf = bytearray(24)
            fcntl.ioctl(self.fd, 0x80184540 + code, buf)          # EVIOCGABS(code)
            _, lo, hi, _, _, _ = struct.unpack("6i", buf)
            return (lo, hi) if hi > lo else default
        except (OSError, ImportError):
            return default

    def _map(self) -> Tuple[int, int]:
        def norm(code):
            lo, hi = self.rng[code]
            return min(1.0, max(0.0, (self.raw[code] - lo) / (hi - lo)))
        x, y = norm(self.ABS_X), norm(self.ABS_Y)
        if self.swap:
            x, y = y, x
        if self.flip_x:
            x = 1.0 - x
        if self.flip_y:
            y = 1.0 - y
        return int(x * (W - 1)), int(y * (H - 1))

    def poll(self) -> List[Tuple[str, Tuple[int, int]]]:
        events = []
        while True:
            try:
                data = os.read(self.fd, self.size * 64)
            except (BlockingIOError, OSError):
                break
            if not data:
                break
            for i in range(0, len(data) - self.size + 1, self.size):
                _, _, typ, code, val = struct.unpack(self.FMT, data[i:i + self.size])
                if typ == self.EV_ABS and code in self.raw:
                    self.raw[code] = val
                    self.moved = True
                elif (typ == self.EV_KEY and code == self.BTN_TOUCH) or \
                        (typ == self.EV_ABS and code == self.ABS_PRESSURE):
                    if val > 0 and not self.down:
                        self.down, self.pending_down = True, True
                    elif val == 0 and self.down:
                        self.down, self.pending_up = False, True
                elif typ == self.EV_SYN:
                    if self.pending_down:
                        self.last = self._map()
                        events.append(("down", self.last))
                        self.pending_down = False
                    elif self.down and self.moved:
                        self.last = self._map()
                        events.append(("move", self.last))
                    if self.pending_up:              # coordinates at lift-off are noisy: use the last good one
                        events.append(("up", self.last))
                        self.pending_up = False
                    self.moved = False
                    if self.debug and events:
                        k, p = events[-1]
                        print(f"touch {k:4s} raw x={self.raw[self.ABS_X]} y={self.raw[self.ABS_Y]} -> screen {p}")
        return events

    def close(self) -> None:
        os.close(self.fd)


# ======================================================================
# Framebuffer output (no SDL video driver needed)
# ======================================================================
def find_pitft_fb() -> str:
    names = ("ili9341", "mi0283qt", "pitft", "st7789", "hx8357", "panel-mipi-dbi", "fbtft")
    base = "/sys/class/graphics"
    if os.path.isdir(base):
        for fb in sorted(os.listdir(base)):
            try:
                with open(f"{base}/{fb}/name") as f:
                    if any(n in f.read().lower() for n in names):
                        return f"/dev/{fb}"
            except OSError:
                pass
    return "/dev/fb1" if os.path.exists("/dev/fb1") else "/dev/fb0"


def surface_to_fb(surf, w: int, h: int, bpp: int, stride: int) -> bytes:
    """pygame surface -> raw framebuffer bytes (RGB565 little-endian, or BGRA / BGR)."""
    import numpy as np
    import pygame
    if surf.get_size() == (h, w) and (w, h) != (h, w):     # portrait framebuffer
        surf = pygame.transform.rotate(surf, 90)
    if surf.get_size() != (w, h):
        surf = pygame.transform.smoothscale(surf, (w, h))
    rgb = pygame.surfarray.array3d(surf).transpose(1, 0, 2)  # (h, w, 3) uint8
    if bpp == 16:
        r = rgb[..., 0].astype(np.uint16)
        g = rgb[..., 1].astype(np.uint16)
        b = rgb[..., 2].astype(np.uint16)
        px = np.ascontiguousarray((((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)).astype("<u2"))
        line = px.view(np.uint8).reshape(h, w * 2)
    elif bpp == 32:
        a = np.full((h, w, 1), 255, np.uint8)
        line = np.concatenate([rgb[..., ::-1], a], axis=2).reshape(h, w * 4)
    elif bpp == 24:
        line = np.ascontiguousarray(rgb[..., ::-1]).reshape(h, w * 3)
    else:
        raise ValueError(f"{bpp} bpp framebuffer not supported")
    if stride > line.shape[1]:
        pad = np.zeros((h, stride - line.shape[1]), np.uint8)
        line = np.concatenate([line, pad], axis=1)
    return line.tobytes()


class FbWriter:
    def __init__(self, dev: str):
        name = os.path.basename(dev)
        sysd = f"/sys/class/graphics/{name}"

        def rd(f, default=None):
            try:
                with open(f"{sysd}/{f}") as fh:
                    return fh.read().strip()
            except OSError:
                return default

        self.bpp = int(rd("bits_per_pixel", "16"))
        w, h = (int(v) for v in rd("virtual_size", f"{W},{H}").split(","))
        mode = (rd("modes", "") or "").splitlines()
        if mode and ":" in mode[0]:                            # e.g. "U:320x240p-0" = visible size
            try:
                w, h = (int(v) for v in mode[0].split(":")[1].split("p")[0].split("x"))
            except ValueError:
                pass
        self.w, self.h = w, h
        self.stride = int(rd("stride", str(w * self.bpp // 8)))
        self.fd = os.open(dev, os.O_RDWR)
        print(f"framebuffer {dev}: {w}x{h}, {self.bpp} bpp, stride {self.stride}")

    def show(self, surf) -> None:
        data = surface_to_fb(surf, self.w, self.h, self.bpp, self.stride)
        os.lseek(self.fd, 0, os.SEEK_SET)
        os.write(self.fd, data)

    def clear(self) -> None:
        os.lseek(self.fd, 0, os.SEEK_SET)
        os.write(self.fd, bytes(self.stride * self.h))

    def close(self) -> None:
        os.close(self.fd)


# ======================================================================
# Drawing
# ======================================================================
def temp_color(t: float) -> Tuple[int, int, int]:
    """Blue (cold) -> purple -> red (hot) along the thermometer range."""
    f = min(1.0, max(0.0, (t - 20.0) / 20.0))
    a, b = (70, 140, 255), (245, 85, 70)
    return tuple(int(a[i] + (b[i] - a[i]) * f) for i in range(3))


class Screen:
    # thermometer geometry
    TUBE = (44, 28, 16, 188)          # x, y, w, h (tube from y 28 to 216)
    BULB = (52, 225, 12)              # cx, cy, r
    Y_HI, Y_LO = 36, 206              # y of SCALE_HI and SCALE_LO
    SCALE_HIT = (0, 22, 128, 218)     # drag area: the whole left column

    def __init__(self, pygame):
        self.pg = pygame
        f = pygame.font.Font
        self.f_big = f(None, 66)
        self.f_mid = f(None, 26)
        self.f_sm = f(None, 19)
        self.f_xs = f(None, 15)
        self.canvas = pygame.Surface((W, H))
        self.scale_rect = pygame.Rect(*self.SCALE_HIT)
        self.buttons = []
        bw = (186 - 2 * 4) // 3
        for i, key in enumerate(("q-", "q+", "run")):
            self.buttons.append((key, pygame.Rect(130 + i * (bw + 4), 204, bw, 32)))
        self.drag_value: Optional[float] = None       # target while the handle is being dragged
        self.disp_mix = float("nan")                  # smoothed marker position
        self._goal = None                             # target the progress bar runs to
        self._start = float("nan")                    # T_mix when that target was set
        self._was_running = False

    # ---- pointer helpers ----
    def in_scale(self, pos) -> bool:
        return self.scale_rect.collidepoint(pos)

    def value_at(self, y: float) -> float:
        v = SCALE_LO + (self.Y_LO - y) / (self.Y_LO - self.Y_HI) * (SCALE_HI - SCALE_LO)
        v = round(v / SET_STEP_C) * SET_STEP_C
        return min(SCALE_HI, max(SCALE_LO, v))

    def y_of(self, v: float) -> float:
        v = min(SCALE_HI + 1.0, max(SCALE_LO - 1.0, v))
        return self.Y_LO - (v - SCALE_LO) / (SCALE_HI - SCALE_LO) * (self.Y_LO - self.Y_HI)

    def hit(self, pos) -> Optional[str]:
        for key, rect in self.buttons:
            if rect.inflate(4, 6).collidepoint(pos):
                return key
        return None

    def text(self, font, s, color, pos, anchor="topleft"):
        img = font.render(s, True, color)
        r = img.get_rect(**{anchor: pos})
        self.canvas.blit(img, r)
        return r

    # ---- small shapes (the default font has no arrow / check glyphs) ----
    def arrow(self, cx, cy, up: bool, color, s=6):
        d = -1 if up else 1
        self.pg.draw.polygon(self.canvas, color, [(cx - s, cy - d * s // 2), (cx + s, cy - d * s // 2),
                                                  (cx, cy + d * s)])

    def check(self, cx, cy, color):
        self.pg.draw.lines(self.canvas, color, False, [(cx - 6, cy), (cx - 2, cy + 4), (cx + 6, cy - 5)], 3)

    # ---- one frame ----
    def draw(self, s: dict, demo: Optional[str], pressed: Optional[str]) -> None:
        pg, c = self.pg, self.canvas
        c.fill(BG)
        fmt = lambda x, d=1: "--" if _nan(x) else f"{x:.{d}f}"
        tm, running, fault = s["t_mix"], s["running"], s["fault"]
        target = self.drag_value if self.drag_value is not None else s["t_set"]

        # smoothed marker so it glides instead of stepping at 5 Hz
        if _nan(tm):
            self.disp_mix = float("nan")
        elif _nan(self.disp_mix):
            self.disp_mix = tm
        else:
            self.disp_mix += (tm - self.disp_mix) * 0.3
        # progress bar origin: T_mix when the target last changed or the run started
        if s["t_set"] != self._goal or (running and not self._was_running):
            self._goal, self._start = s["t_set"], tm
        self._was_running = running

        # ---------------- header ----------------
        self.text(self.f_sm, "MIX TEMP", DIM, (6, 4))
        badge = pg.Rect(0, 0, 92, 17)
        badge.midtop = (172, 2)
        pg.draw.rect(c, MODE_COLORS.get(s["mode"], LINE), badge, border_radius=4)
        self.text(self.f_xs, s["mode"].replace("_", " "), TEXT, badge.center, "center")
        tags = (["SIM"] if s["sim"] else []) + ([demo] if demo else [])
        t = int(s["t"])
        tags.append(f"{t // 60:02d}:{t % 60:02d}")
        self.text(self.f_xs, "  ".join(tags), DIM, (W - 6, 5), "topright")

        # ---------------- thermometer ----------------
        tx, ty, tw, th = self.TUBE
        bx, by, br = self.BULB
        pg.draw.rect(c, PANEL, (0, 22, 126, H - 22), border_radius=6)
        pg.draw.rect(c, (40, 46, 56), (tx, ty, tw, th), border_radius=tw // 2)
        pg.draw.circle(c, (40, 46, 56), (bx, by), br)
        for v in range(int(SCALE_LO), int(SCALE_HI) + 1):            # ticks + labels
            y = self.y_of(v)
            major = v % 5 == 0
            pg.draw.line(c, DIM if major else LINE, (tx - (7 if major else 4), y), (tx - 1, y))
            if major:
                self.text(self.f_xs, f"{v}", DIM, (tx - 9, y), "midright")
        lo, hi = s["reach"]                                           # mixable range
        if not (_nan(lo) or _nan(hi)):
            pg.draw.line(c, REACH, (tx + tw + 3, self.y_of(hi)), (tx + tw + 3, self.y_of(lo)), 3)
        if not _nan(self.disp_mix):                                   # liquid column
            col = temp_color(self.disp_mix)
            ytop = self.y_of(self.disp_mix)
            pg.draw.rect(c, col, (tx + 4, ytop, tw - 8, by - ytop), border_radius=4)
            pg.draw.circle(c, col, (bx, by), br - 4)
        else:
            pg.draw.circle(c, LINE, (bx, by), br - 4)

        # target handle (right of the tube), dashed line across
        yt = self.y_of(target)
        dragging = self.drag_value is not None
        for x in range(tx - 2, tx + tw + 2, 4):
            pg.draw.line(c, SET, (x, yt), (x + 2, yt), 2)
        pill = pg.Rect(tx + tw + 9, 0, 60 if not dragging else 64, 22 if not dragging else 26)
        pill.centery = int(yt)
        pg.draw.polygon(c, SET, [(tx + tw + 1, yt), (pill.x + 1, yt - 7), (pill.x + 1, yt + 7)])
        pg.draw.rect(c, SET if not dragging else (255, 228, 120), pill, border_radius=6)
        self.text(self.f_sm if not dragging else self.f_mid, f"{target:.1f}", (30, 24, 8),
                  (pill.x + 6, pill.centery), "midleft")
        for i in (-3, 0, 3):                                          # grip
            pg.draw.line(c, (150, 115, 20), (pill.right - 9, pill.centery + i), (pill.right - 4, pill.centery + i))

        # current-temperature marker (left of the tube, over the labels)
        if not _nan(self.disp_mix):
            ym = self.y_of(self.disp_mix)
            mp = pg.Rect(2, 0, 34, 17)
            mp.centery = int(ym)
            pg.draw.rect(c, MIX, mp, border_radius=5)
            pg.draw.polygon(c, MIX, [(mp.right, ym - 5), (tx - 1, ym), (mp.right, ym + 5)])
            self.text(self.f_xs, f"{tm:.1f}", (25, 15, 45), mp.center, "center")

        # ---------------- right panel ----------------
        rp = pg.Rect(130, 22, 186, 178)
        pg.draw.rect(c, PANEL, rp, border_radius=6)
        self.text(self.f_xs, "now", DIM, (rp.x + 8, rp.y + 5))
        r = self.text(self.f_big, fmt(tm), MIX, (rp.x + 6, rp.y + 15))
        self.text(self.f_sm, "°C", MIX, (r.right + 2, r.y + 8))
        if dragging:
            self.text(self.f_sm, f"set to {target:.1f} °C ?", SET, (rp.x + 8, rp.y + 64))
            self.text(self.f_xs, "release to apply", DIM, (rp.x + 8, rp.y + 82))
        else:
            self.text(self.f_xs, "target", DIM, (rp.x + 8, rp.y + 75))
            self.text(self.f_mid, f"{target:.1f} °C", SET, (rp.x + 52, rp.y + 70))

        # status pill + progress
        e = target - tm if not _nan(tm) else float("nan")
        limited = running and abs(e) > REACHED_C and (
            s["mode"] in ("COLD_ONLY", "HOT_ONLY") or
            any(w.startswith(("setpoint", "ratio at its limit")) for w in s["warnings"]))
        st = pg.Rect(rp.x + 8, rp.y + 96, rp.w - 16, 24)
        if fault:
            label, col, right, icon = "FAULT", (170, 40, 40), "", None
        elif not running:
            label, col, right, icon = "STOPPED", (80, 88, 100), "press RUN", None
        elif _nan(e):
            label, col, right, icon = "NO READING", (80, 88, 100), "", None
        elif abs(e) <= REACHED_C:
            label, col, right, icon = "REACHED", OKC, f"{e:+.1f} °C", "check"
        elif limited:
            label, col, right, icon = "LIMIT", (190, 120, 20), "out of reach", "up" if e > 0 else "down"
        elif e > 0:
            label, col, right, icon = "HEATING", (205, 90, 50), f"{e:.1f} °C to go", "up"
        else:
            label, col, right, icon = "COOLING", (50, 110, 210), f"{-e:.1f} °C to go", "down"
        if dragging:
            label, col, right, icon = "NEW TARGET", (150, 120, 30), "", None
        pg.draw.rect(c, col, st, border_radius=6)
        x0 = st.x + 8
        if icon == "check":
            self.check(st.x + 13, st.centery, TEXT)
            x0 = st.x + 24
        elif icon in ("up", "down"):
            self.arrow(st.x + 13, st.centery, icon == "up", TEXT)
            x0 = st.x + 24
        self.text(self.f_sm, label, TEXT, (x0, st.centery), "midleft")
        if right:
            self.text(self.f_xs, right, TEXT, (st.right - 7, st.centery), "midright")

        pb = pg.Rect(st.x, st.bottom + 5, st.w, 7)
        pg.draw.rect(c, (45, 52, 63), pb, border_radius=3)
        if running and not _nan(tm) and not fault and not dragging:
            if abs(e) <= REACHED_C:
                frac = 1.0
            elif _nan(self._start) or abs(self._goal - self._start) < 0.2:
                frac = 0.0
            else:
                frac = min(1.0, max(0.0, (tm - self._start) / (self._goal - self._start)))
            if frac > 0:
                pg.draw.rect(c, OKC if frac >= 1.0 else col, (pb.x, pb.y, max(6, int(pb.w * frac)), pb.h),
                             border_radius=3)

        # tanks and flows
        y = pb.bottom + 5
        for name, colr, lab in (("hot", HOT, "HOT"), ("cold", COLD, "COLD")):
            fl = s["flow"][name]
            self.text(self.f_xs, lab, colr, (rp.x + 8, y))
            tt = fmt(s[f"t_{name}"]) + " °C" + ("*" if name == "cold" and s["cold_fixed"] else "")
            self.text(self.f_xs, tt, TEXT, (rp.x + 44, y))
            if fl["mode"] in ("PURGE", "FAULT"):
                qtxt, qcol = fl["mode"].lower(), HOT if fl["mode"] == "FAULT" else WARN
            else:
                qtxt, qcol = f"{fmt(fl['q'], 0)} mL/min", DIM
            self.text(self.f_xs, qtxt, qcol, (rp.right - 8, y), "topright")
            y += 13
        hot_pct = 100 * s["r"] if running else 0
        self.text(self.f_xs, f"total {s['q_total']:.0f} mL/min", DIM, (rp.x + 8, y))
        self.text(self.f_xs, f"hot {hot_pct:.0f}%", DIM, (rp.right - 8, y), "topright")

        if fault:                                                     # banner over status + flows
            band = pg.Rect(rp.x + 3, st.y - 2, rp.w - 6, rp.bottom - st.y)
            pg.draw.rect(c, (120, 20, 20), band, border_radius=6)
            self.text(self.f_sm, "FAULT - pumps off", TEXT, (band.x + 8, band.y + 5))
            for i, line in enumerate(_wrap(self.f_xs, fault, band.w - 16)[:3]):
                self.text(self.f_xs, line, TEXT, (band.x + 8, band.y + 25 + i * 14))
            self.text(self.f_xs, "press RESET", (255, 200, 200), (band.right - 8, band.bottom - 4), "bottomright")
        elif s["warnings"] and not limited and not dragging and running:
            self.text(self.f_xs, s["warnings"][0][:30], WARN, (rp.x + 8, rp.bottom - 13))

        # ---------------- buttons ----------------
        run_label = "RESET" if fault else ("STOP" if running else "RUN")
        labels = {"q-": "Q−", "q+": "Q+", "run": run_label}
        for key, rect in self.buttons:
            col = (60, 68, 82)
            if key == "run":
                col = (170, 40, 40) if fault else (150, 70, 40) if running else (30, 130, 70)
            if key == pressed:
                col = tuple(min(255, v + 50) for v in col)
            pg.draw.rect(c, col, rect, border_radius=6)
            self.text(self.f_sm, labels[key], TEXT, rect.center, "center")


def _wrap(font, text: str, width: int) -> List[str]:
    lines, cur = [], ""
    for word in text.split():
        trial = f"{cur} {word}".strip()
        if font.size(trial)[0] <= width or not cur:
            cur = trial
        else:
            lines.append(cur)
            cur = word
    if cur:
        lines.append(cur)
    return lines


# ======================================================================
# Main loop
# ======================================================================
def main() -> None:
    ap = argparse.ArgumentParser(description="PiTFT demo UI for the mix-temperature loop",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--sim", action="store_true", help="simulated rig (no pumps, no probes)")
    ap.add_argument("--fb", nargs="?", const="auto", help="draw on a framebuffer (default: find the PiTFT)")
    ap.add_argument("--headless", action="store_true", help="no display (tests)")
    ap.add_argument("--scale", type=int, default=None, help="window zoom (default 2 on a PC)")
    ap.add_argument("--touch", default=None, help="evdev touch device for --fb (default /dev/input/touchscreen)")
    ap.add_argument("--touch-swap", action="store_true")
    ap.add_argument("--touch-flip-x", action="store_true")
    ap.add_argument("--touch-flip-y", action="store_true")
    ap.add_argument("--touch-debug", action="store_true", help="print raw touch coordinates")
    ap.add_argument("--no-buttons", action="store_true", help="do not use the PiTFT GPIO buttons")
    ap.add_argument("--setpoint", type=float, default=30.0, help="C")
    ap.add_argument("--flow", type=float, default=300.0, help="total flow, mL/min")
    ap.add_argument("--demo", nargs="?", type=float, const=20.0,
                    help=f"start running and step the target through {DEMO_SETPOINTS} every N s (default 20)")
    ap.add_argument("--fps", type=float, default=20.0)
    ap.add_argument("--cold-temp", type=float, help="fixed cold-water temperature, C (no COLD probe)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5725)
    ap.add_argument("--duration", type=float, help="quit after N s")
    ap.add_argument("--screenshot", help="save the last frame to this PNG on exit")
    args = ap.parse_args()

    if args.fb or args.headless:
        os.environ["SDL_VIDEODRIVER"] = "dummy"          # frames go to the framebuffer / nowhere
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    try:
        import pygame
    except ImportError:
        sys.exit("pygame is missing: pip install pygame-ce (see requirements.txt)")

    from temp_control import build

    pygame.display.init()
    pygame.font.init()
    window = fb = touch = buttons = None
    scale = 1
    if args.fb:
        dev = find_pitft_fb() if args.fb == "auto" else args.fb
        fb = FbWriter(dev)
        tdev = args.touch or "/dev/input/touchscreen"
        if os.path.exists(tdev):
            try:
                touch = EvdevTouch(tdev, args.touch_swap, args.touch_flip_x, args.touch_flip_y,
                                   args.touch_debug)
            except OSError as e:
                print(f"touch disabled ({tdev}: {e})")
        else:
            print(f"touch disabled ({tdev} not found)")
    elif not args.headless:
        scale = args.scale or (1 if sys.platform == "linux" and os.path.exists("/dev/fb1") else 2)
        window = pygame.display.set_mode((W * scale, H * scale))
        pygame.display.set_caption("Mix temperature - PiTFT UI" + (" (sim)" if args.sim else ""))
    if not args.no_buttons and sys.platform == "linux":
        try:
            buttons = PiTFTButtons()
        except Exception as e:                            # no gpiod, or pins busy
            print(f"PiTFT buttons disabled ({type(e).__name__}: {e})")

    ctrl, rig = build(args.sim, cold_temp=args.cold_temp, host=args.host, port=args.port)
    ctrl.set_setpoint(args.setpoint)
    ctrl.set_total_flow(args.flow)
    ctrl.start()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # -> finally: pumps off

    screen = Screen(pygame)
    clock = pygame.time.Clock()
    t_start = time.monotonic()
    demo_i, demo_next = 0, None
    if args.demo:
        ctrl.set_setpoint(DEMO_SETPOINTS[0])
        ctrl.run()
        demo_next = time.monotonic() + args.demo
    pressed, pressed_until = None, 0.0
    print("UI running. Drag the thermometer to set the temperature. Quit: GPIO27 / q / Esc / Ctrl-C")

    def act(key: str) -> bool:
        """Apply one command. Returns False to quit."""
        nonlocal demo_next
        if key in ("set+", "up"):
            ctrl.set_setpoint(min(SCALE_HI, ctrl.t_set + SET_STEP_C))
            demo_next = None                              # user took over the demo
        elif key in ("set-", "down"):
            ctrl.set_setpoint(max(SCALE_LO, ctrl.t_set - SET_STEP_C))
            demo_next = None
        elif key == "q+":
            ctrl.set_total_flow(ctrl.q_total + FLOW_STEP)
        elif key == "q-":
            ctrl.set_total_flow(ctrl.q_total - FLOW_STEP)
        elif key == "run":
            ctrl.toggle()
        elif key == "reset":
            ctrl.reset()
        elif key == "fault" and rig is not None:
            print("sim: MIX probe " + ("open" if rig.inject_probe_fault() else "reconnected"))
        elif key == "quit":
            return False
        return True

    def pointer(kind: str, pos) -> Optional[str]:
        """Touch / mouse: drag on the thermometer sets the target (on release); taps hit buttons."""
        nonlocal demo_next, pressed, pressed_until
        if kind == "down":
            if screen.in_scale(pos):
                screen.drag_value = screen.value_at(pos[1])
                return None
            key = screen.hit(pos)
            if key:
                pressed, pressed_until = key, time.monotonic() + 0.15
            return key
        if screen.drag_value is None:
            return None
        if kind == "move":
            screen.drag_value = screen.value_at(pos[1])
        elif kind == "up":
            ctrl.set_setpoint(screen.drag_value)
            screen.drag_value = None
            demo_next = None
        return None

    keymap = {pygame.K_UP: "set+", pygame.K_DOWN: "set-", pygame.K_RIGHT: "q+", pygame.K_LEFT: "q-",
              pygame.K_SPACE: "run", pygame.K_RETURN: "run", pygame.K_r: "reset", pygame.K_f: "fault",
              pygame.K_q: "quit", pygame.K_ESCAPE: "quit"}
    try:
        running = True
        while running:
            cmds: List[str] = []
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    cmds.append("quit")
                elif ev.type == pygame.KEYDOWN and ev.key in keymap:
                    cmds.append(keymap[ev.key])
                elif ev.type in (pygame.MOUSEBUTTONDOWN, pygame.MOUSEBUTTONUP, pygame.MOUSEMOTION):
                    if getattr(ev, "button", 1) != 1 and ev.type != pygame.MOUSEMOTION:
                        continue
                    kind = {pygame.MOUSEBUTTONDOWN: "down", pygame.MOUSEBUTTONUP: "up",
                            pygame.MOUSEMOTION: "move"}[ev.type]
                    key = pointer(kind, (ev.pos[0] // scale, ev.pos[1] // scale))
                    if key:
                        cmds.append(key)
            if touch:
                for kind, pos in touch.poll():
                    key = pointer(kind, pos)
                    if key:
                        cmds.append(key)
            if buttons:
                cmds.extend(buttons.poll())
            for cmd in cmds:
                if not act(cmd):
                    running = False
            if demo_next and time.monotonic() >= demo_next:
                if ctrl.running:
                    demo_i = (demo_i + 1) % len(DEMO_SETPOINTS)
                    ctrl.set_setpoint(DEMO_SETPOINTS[demo_i])
                demo_next = time.monotonic() + args.demo
            if args.duration and time.monotonic() - t_start >= args.duration:
                running = False

            if time.monotonic() > pressed_until:
                pressed = None
            screen.draw(ctrl.state(), "DEMO" if demo_next else None, pressed)
            if window:
                if scale == 1:
                    window.blit(screen.canvas, (0, 0))
                else:
                    pygame.transform.scale(screen.canvas, window.get_size(), window)
                pygame.display.flip()
            elif fb:
                fb.show(screen.canvas)
            clock.tick(args.fps)
    except KeyboardInterrupt:
        pass
    finally:
        print("stopping: pumps off")
        ctrl.close()
        if args.screenshot:
            pygame.image.save(screen.canvas, args.screenshot)
            print(f"saved {args.screenshot}")
        for part in (buttons, touch):
            if part:
                part.close()
        if fb:
            fb.clear()
            fb.close()
        pygame.quit()
        if ctrl.log_path:
            print(f"log: data/{ctrl.log_path.name}")


if __name__ == "__main__":
    main()
