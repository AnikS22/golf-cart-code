"""Supervisor: arbitrates operator > safety gates > autonomy, and owns the Jetson
request byte. Runs on the Jetson (Orin NX) next to the DBW bridge.

Priority, highest first:
  1. Operator link lost or SOFT E-STOP pressed -> request FAULT (latched)
  2. Operator DISENGAGE -> request DISENGAGED
  3. Operator stick/trigger input -> TELEOP (operator drives through the DBW path)
  4. Deadman released in AUTO -> controlled stop, hold
  5. Localization DEGRADED > 4 s or LOST -> controlled stop, hold until OK for 2 s
  6. Autonomy command

`hw` in update() is whatever performs the HUMAN actions the operator's buttons stand
for. On the real cart those are physical: the wireless e-stop is its own radio in the
hardware loop, ARM is the dash button, clearing a FAULT is a key cycle. CartHumanActions
below only reports them. The sim's CartHardware performs them on the simulated cart.
"""
import math
import sys

from . import protocol as dbw

TELEOP_VMAX = 2.0          # m/s, operator teleop speed cap
STOP_DECEL = 1.5           # m/s^2 for supervisor controlled stops


class Supervisor:
    def __init__(self, deadman_required=True):
        self.deadman_required = deadman_required
        self.mode = "IDLE"               # IDLE | AUTO | TELEOP | ESTOP
        self.request = dbw.DISENGAGED
        self.hold_reason = ""
        self.loc_bad_since = None
        self.loc_ok_since = None
        self.last_link_t = 0.0
        self.events = []                 # (t, text) for the log / HUD
        self.estop_t = None

    def _ev(self, t, txt):
        if not self.events or self.events[-1][1] != txt:
            self.events.append((round(t, 2), txt))

    def update(self, t, op, master_state, loc_health, auto_cmd, v_est, hw):
        """op: OperatorInput. auto_cmd: (road_angle, v_ref) or None.
        Returns (request_state, command or None, hold_reason)."""
        # ---- 1. link + soft e-stop (latched) ----
        if op.link_ok:
            self.last_link_t = t
        link_lost = t - self.last_link_t > 0.5
        hw.wireless_estop(op.hw_estop_open)
        if (op.estop or link_lost) and self.mode != "ESTOP":
            self.mode, self.estop_t = "ESTOP", t
            self._ev(t, "SOFT E-STOP (link lost)" if link_lost else "SOFT E-STOP (operator)")
        if master_state == dbw.FAULT and self.mode != "ESTOP":
            # firmware faulted on its own (watchdog, EPAS, wheel override, HW loop):
            # same latch, same recovery (operator CLEAR = key cycle)
            self.mode, self.estop_t = "ESTOP", t
            self._ev(t, "firmware FAULT")
        if self.mode == "ESTOP":
            self.request = dbw.FAULT
            if op.clear and v_est < 0.1 and not link_lost:
                hw.key_cycle()           # sticky FAULT needs a key cycle — done by the human
                self.mode, self.request = "IDLE", dbw.DISENGAGED
                self._ev(t, "cleared (key cycle)")
            return self.request, None, "E-STOP"

        if op.arm:
            hw.press_arm()
            self._ev(t, "ARM pressed")
        if op.disengage:
            self.mode, self.request = "IDLE", dbw.DISENGAGED
            self._ev(t, "operator DISENGAGE")
        if op.engage and master_state in (dbw.ARMED, dbw.ACTIVE):
            self.mode, self.request = "AUTO", dbw.ACTIVE
            self._ev(t, "operator ENGAGE")
        if master_state == dbw.DISENGAGED and self.mode in ("AUTO", "TELEOP") and self.request == dbw.ACTIVE \
                and getattr(self, "_was_active", False):
            # driver took over at the firmware level (brake pedal / wheel touch / dash)
            self.mode, self.request = "IDLE", dbw.DISENGAGED
            self._ev(t, "firmware DISENGAGED (driver)")
        self._was_active = master_state == dbw.ACTIVE
        if self.mode == "IDLE":
            return self.request, None, "idle"

        # ---- 3. teleop takeover ----
        if abs(op.steer) > 0.3 or op.throttle > 0.1 or op.brake > 0.1:
            if self.mode != "TELEOP":
                self._ev(t, "operator TAKEOVER (teleop)")
            self.mode = "TELEOP"
        if self.mode == "TELEOP":
            if not op.deadman:
                return self.request, (0.0, 0.0), "teleop: deadman released"
            v_ref = TELEOP_VMAX * op.throttle if op.brake < 0.05 else 0.0
            return self.request, (op.steer * math.radians(28), v_ref), "teleop"

        # ---- 4. deadman ----
        if self.deadman_required and not op.deadman:
            self._ev(t, "deadman released -> stop")
            return self.request, ((auto_cmd or (0.0, 0))[0], 0.0), "deadman released"

        # ---- 5. localization gate ----
        if loc_health == "OK":
            self.loc_bad_since = None
            self.loc_ok_since = self.loc_ok_since if self.loc_ok_since is not None else t
        else:
            self.loc_ok_since = None
            self.loc_bad_since = self.loc_bad_since if self.loc_bad_since is not None else t
        if loc_health == "LOST" or (self.loc_bad_since is not None and t - self.loc_bad_since > 4.0):
            self.hold_reason = f"localization {loc_health}"
            self._ev(t, f"hold: localization {loc_health}")
            return self.request, ((auto_cmd or (0.0, 0))[0], 0.0), self.hold_reason
        if self.loc_ok_since is not None and t - self.loc_ok_since < 2.0 and self.hold_reason:
            return self.request, ((auto_cmd or (0.0, 0))[0], 0.0), "localization recovering"
        self.hold_reason = ""

        # ---- 6. autonomy ----
        if auto_cmd is None:
            return self.request, (0.0, 0.0), "no plan"
        steer, v_ref = auto_cmd
        if loc_health == "DEGRADED":
            v_ref = min(v_ref, 0.8)
        return self.request, (steer, v_ref), "auto" if loc_health == "OK" else "auto (slow: GNSS degraded)"


class CartHumanActions:
    """The real cart: these happen in hardware, by a person. Software only says so."""

    def __init__(self, log=None):
        self.log = log or (lambda m: print(m, file=sys.stderr))
        self._said = set()

    def _once(self, msg):
        if msg not in self._said:
            self._said.add(msg)
            self.log(msg)

    def wireless_estop(self, open_):
        pass                     # the Telecrane receiver is wired into the E-stop loop itself

    def press_arm(self):
        self._once("ARM is the physical dash button on the cart: press it there.")

    def key_cycle(self):
        self.log("FAULT is latched in the Teensies: turn the key OFF, wait 3 s, ON.")
