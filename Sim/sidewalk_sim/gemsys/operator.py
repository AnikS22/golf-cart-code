"""The operator's controller: the MASTER of the system.

Everything the autonomy does is subordinate to this device. Three sources, same
`OperatorInput` out:

  GamepadOperator   any SDL game controller (Logitech F710 in D mode on macOS, Xbox, PS)
                    via pygame — same layout as Software/teleop_serial/gem_gamepad.py
  KeyboardOperator  keys from the live view window (no pad needed)
  ScriptedOperator  a timeline of operator actions, for repeatable safety tests

Controls (pad / keyboard):
  RB held  / SPACE toggles   DEADMAN — autonomy only moves while it is held
  BACK     / ESC             SOFT E-STOP (latched): Jetson requests FAULT -> both
                             Teensies fault -> brake applied (fail-to-applied)
  Y        / K               WIRELESS HARDWARE E-STOP toggle (models the Telecrane
                             F24-8D contact in the series loop -> Kilovac drops 12 V)
  A        / A               ARM (stands in for the physical dash ARM button)
  X        / E               ENGAGE autonomy (Jetson request ACTIVE, from ARMED only)
  B        / D               DISENGAGE (hand back to the driver)
  START    / C               CLEAR e-stop (after the cart has stopped) = key cycle
  L-stick  / arrows          TELEOP steer; RT / UP throttle; LT / DOWN brake —
                             any deliberate stick/trigger input takes over from AUTO
Link loss (no input for 0.5 s, pad unplugged / out of range) = SOFT E-STOP.

On the real cart the SOFT e-stop rides the DBW bus (software), so the hardware
loop — dash/passenger mushrooms + the wireless e-stop receiver — stays the only
true kill path (CLAUDE.md: software is never in the kill path).
"""
from gem_drive.gamepad import OperatorInput  # noqa: F401  (shared with the cart)


class ScriptedOperator:
    """events: list of (t, action, value). Actions: deadman(bool), estop, clear, arm,
    engage, disengage, hw_estop(bool), link(bool), steer(float), throttle(float), brake(float)."""

    def __init__(self, events, deadman=True):
        self.events = sorted(events, key=lambda e: e[0])
        self.i = 0
        self.level = dict(deadman=deadman, hw_estop=False, link=True, steer=0.0, throttle=0.0, brake=0.0)

    def poll(self, t):
        inp = OperatorInput(t=t, source="script")
        while self.i < len(self.events) and self.events[self.i][0] <= t:
            _, act, *val = self.events[self.i]
            self.i += 1
            if act in self.level:
                self.level[act] = val[0] if val else True
            else:
                setattr(inp, act, True)
        L = self.level
        inp.deadman, inp.hw_estop_open, inp.link_ok = bool(L["deadman"]), bool(L["hw_estop"]), bool(L["link"])
        inp.steer, inp.throttle, inp.brake = float(L["steer"]), float(L["throttle"]), float(L["brake"])
        return inp


class KeyboardOperator:
    """Fed from cv2.waitKey codes by the live viewer."""
    def __init__(self):
        self.deadman = False
        self.hw_estop = False
        self.pending = set()
        self.steer = self.throttle = self.brake = 0.0

    def key(self, k):
        if k < 0:
            return
        c = chr(k & 0xFF).lower() if (k & 0xFF) < 128 else ""
        if k == 27:
            self.pending.add("estop")
        elif c == " ":
            self.deadman = not self.deadman
        elif c == "k":
            self.hw_estop = not self.hw_estop
        elif c in "aedc":
            self.pending.add({"a": "arm", "e": "engage", "d": "disengage", "c": "clear"}[c])
        elif k in (2, 81):     # left arrow
            self.steer = min(1.0, self.steer + 0.25)
        elif k in (3, 83):     # right
            self.steer = max(-1.0, self.steer - 0.25)
        elif k in (0, 82):     # up
            self.throttle, self.brake = min(1.0, self.throttle + 0.25), 0.0
        elif k in (1, 84):     # down
            self.throttle, self.brake = 0.0, min(1.0, self.brake + 0.34)
        elif c == "x":
            self.steer = self.throttle = self.brake = 0.0

    def poll(self, t):
        inp = OperatorInput(t=t, source="keyboard", deadman=self.deadman, hw_estop_open=self.hw_estop,
                            steer=self.steer, throttle=self.throttle, brake=self.brake)
        for p in self.pending:
            setattr(inp, p, True)
        self.pending.clear()
        return inp


class GamepadOperator:
    """SDL GameController (standardised buttons) through pygame."""
    LINK_TIMEOUT = 0.5

    def __init__(self, index=0):
        import os
        os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
        import pygame
        from pygame._sdl2 import controller
        pygame.init()
        controller.init()
        if controller.get_count() <= index:
            raise RuntimeError("no game controller found (F710: slide the switch to D on macOS; or use --keyboard)")
        self.pg, self.ctl = pygame, controller.Controller(index)
        self.name = self.ctl.name
        self.prev = {}
        self.hw_estop = False
        self.last_ok = None

    def _btn(self, name):
        return bool(self.ctl.get_button(getattr(self.pg, f"CONTROLLER_BUTTON_{name}")))

    def _ax(self, name):
        return self.ctl.get_axis(getattr(self.pg, f"CONTROLLER_AXIS_{name}")) / 32767.0

    def poll(self, t):
        self.pg.event.pump()
        inp = OperatorInput(t=t, source=f"pad:{self.name}")
        if not self.ctl.attached():
            inp.link_ok = False
            return inp
        edges = {}
        for b in ("BACK", "START", "A", "X", "B", "Y"):
            now = self._btn(b)
            edges[b] = now and not self.prev.get(b, False)
            self.prev[b] = now
        if edges["Y"]:
            self.hw_estop = not self.hw_estop
        inp.deadman = self._btn("RIGHTSHOULDER")
        inp.estop, inp.clear = edges["BACK"], edges["START"]
        inp.arm, inp.engage, inp.disengage = edges["A"], edges["X"], edges["B"]
        inp.hw_estop_open = self.hw_estop
        sx = -self._ax("LEFTX")
        inp.steer = 0.0 if abs(sx) < 0.14 else sx
        inp.throttle = max(0.0, self._ax("TRIGGERRIGHT"))
        inp.brake = max(0.0, self._ax("TRIGGERLEFT"))
        return inp
