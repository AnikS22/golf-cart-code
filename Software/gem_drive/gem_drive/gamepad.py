"""The operator's controller: the master of the software stack (never of the kill path).

`OperatorInput` is what the supervisor consumes, from any source. On the cart the
source is the Logitech F710 on the Jetson's /dev/input/js0 (Linux joystick API,
D mode, same device setup as Software/teleop_serial/README.md). The sim has its own
sources (pygame pad, keyboard, scripted) in gemsys/operator.py.

Button map: Software/teleop_serial/gem_gamepad_map.json if it exists (written by
`gem_gamepad.py --calibrate`: deadman, e-stop, clear, steer axis, brake), plus the keys
only this stack uses, with F710 D-mode defaults:

    BTN_DEADMAN    5  RB      hold: autonomy / teleop may move the cart
    BTN_ESTOP      8  BACK    SOFT e-stop (latched): request FAULT -> brake applied
    BTN_CLEAR      9  START   clear after a key cycle
    BTN_ENGAGE     0  X       engage autonomy (cart must be ARMED at the dash)
    BTN_DISENGAGE  2  B       hand back to the driver
    AXIS_STEER     0          teleop steer (left stick)
    BRAKE_*        LT (button 6 in D mode)      teleop brake
    THROTTLE_*     RT (button 7 in D mode)      teleop throttle (supervisor caps 2 m/s)

Link loss: an unplugged receiver is detected (link_ok False -> soft e-stop). A pad that
sleeps or leaves range is NOT: the receiver stays on USB and the joystick API only
reports changes, so a deadman held at the moment the radio drops stays "held".
If `--monitor` on the Jetson shows the F710 streaming events while held still, set
deadman_refresh_s (e.g. 0.5) so a silent pad releases the deadman. Either way the
wireless E-stop is the kill path, not this.
"""
import json
import os
import struct
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass
class OperatorInput:
    t: float = 0.0
    link_ok: bool = True
    deadman: bool = False
    estop: bool = False          # edge
    clear: bool = False          # edge
    arm: bool = False            # edge
    engage: bool = False         # edge
    disengage: bool = False      # edge
    hw_estop_open: bool = False  # level: wireless e-stop pressed (loop open) — sim only
    steer: float = 0.0           # -1 right .. +1 left
    throttle: float = 0.0
    brake: float = 0.0
    source: str = ""


DEFAULT_MAP = dict(BTN_DEADMAN=5, BTN_ESTOP=8, BTN_CLEAR=9, BTN_ENGAGE=0, BTN_DISENGAGE=2,
                   AXIS_STEER=0, STEER_INVERT=False,
                   BRAKE_KIND="button", BRAKE_INDEX=6, BRAKE_REST=-32767, BRAKE_FULL=32767,
                   THROTTLE_KIND="button", THROTTLE_INDEX=7, THROTTLE_REST=-32767, THROTTLE_FULL=32767)
TELEOP_MAP = Path(__file__).resolve().parents[2] / "teleop_serial" / "gem_gamepad_map.json"


class NoOperator:
    """Shadow / replay: nobody holds a pad. Never engages."""

    def poll(self, t):
        return OperatorInput(t=t, source="none")


class JoystickOperator:
    EVENT_FMT = "IhBB"           # time ms, value, type, number (linux/joystick.h)
    JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80
    def __init__(self, path="/dev/input/js0", map_path=None, deadman_refresh_s=None):
        self.path = path
        self.deadman_refresh_s = deadman_refresh_s
        self.m = dict(DEFAULT_MAP)
        mp = Path(map_path) if map_path else TELEOP_MAP
        if mp.exists():
            self.m.update(json.loads(mp.read_text()))
        self.fd = None
        self.buttons, self.axes, self.prev = {}, {}, {}
        self.last_event = -1e9
        self.ramp = {"brake": 0.0, "throttle": 0.0}
        self._open()

    def _open(self):
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError:
            self.fd = None

    def _read(self):
        if self.fd is None:
            self._open()
            if self.fd is None:
                return False
        size = struct.calcsize(self.EVENT_FMT)
        while True:
            try:
                data = os.read(self.fd, size * 64)
            except BlockingIOError:
                return True
            except OSError:                      # unplugged
                os.close(self.fd)
                self.fd = None
                return False
            if not data:
                return True
            for i in range(0, len(data) - size + 1, size):
                _, value, etype, num = struct.unpack(self.EVENT_FMT, data[i:i + size])
                if etype & self.JS_BUTTON:
                    self.buttons[num] = bool(value)
                elif etype & self.JS_AXIS:
                    self.axes[num] = value
                if not etype & self.JS_INIT:
                    self.last_event = time.monotonic()

    def _btn(self, key):
        return self.buttons.get(self.m[key], False)

    def _edge(self, key):
        now = self._btn(key)
        e = now and not self.prev.get(key, False)
        self.prev[key] = now
        return e

    def _pedal(self, name, dt):
        kind, idx = self.m[f"{name.upper()}_KIND"], self.m[f"{name.upper()}_INDEX"]
        if kind == "axis":
            rest, full = self.m[f"{name.upper()}_REST"], self.m[f"{name.upper()}_FULL"]
            v = (self.axes.get(idx, rest) - rest) / ((full - rest) or 1)
            return min(1.0, max(0.0, v))
        held = self.buttons.get(idx, False)      # digital trigger: ramp 0 -> 1 over 1 s
        self.ramp[name] = min(1.0, self.ramp[name] + dt) if held else 0.0
        return self.ramp[name]

    def poll(self, t):
        dt = t - getattr(self, "_t", t)
        self._t = t
        inp = OperatorInput(t=t, source=f"js:{self.path}")
        if not self._read():
            inp.link_ok = False
            return inp
        fresh = self.deadman_refresh_s is None or time.monotonic() - self.last_event < self.deadman_refresh_s
        inp.deadman = self._btn("BTN_DEADMAN") and fresh
        inp.estop = self._edge("BTN_ESTOP")
        inp.clear = self._edge("BTN_CLEAR")
        inp.engage = self._edge("BTN_ENGAGE")
        inp.disengage = self._edge("BTN_DISENGAGE")
        sx = -self.axes.get(self.m["AXIS_STEER"], 0) / 32767.0
        if self.m.get("STEER_INVERT"):
            sx = -sx
        inp.steer = 0.0 if abs(sx) < 0.14 else sx
        inp.brake = self._pedal("brake", dt)
        inp.throttle = self._pedal("throttle", dt) if inp.brake < 0.05 else 0.0
        return inp
