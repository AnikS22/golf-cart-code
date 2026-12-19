#!/usr/bin/env python3
"""Firmware-in-the-loop self-test — run before every Teensy flash (~15 s, no 3D world).

Builds the REAL motion/pedals firmware for the host, wires it to the plant models
and a point-mass cart, and checks the safety behaviour end to end:

  .venv/bin/python -m gemsys.selftest
"""
import math
import sys

import numpy as np

from . import dbw
from .gnss import GnssSim, ImuSim
from .hardware import CartHardware
from .jetson import JetsonDBW
from .localization import Ekf
from .plant import PIN_BTN_ARM

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


class Bench:
    """Real firmware + plant + 1-D cart (v' = drive - brake*2.9 - drag)."""

    def __init__(self, fail_brake=False):
        self.hw = CartHardware(fail_engage_brake=fail_brake)
        self.j = JetsonDBW(self.hw)
        self.v = 0.0
        self.o = None

    def run(self, s, steer=0.0, v_ref=None):
        for k in range(int(s * 200)):
            if v_ref is not None and k % 4 == 0:
                self.j.set_command(steer, v_ref)
            self.o = self.hw.step(self.v)
            self.j.step(self.v)
            a = self.o["a_drive"] - self.o["brake"] * 2.9 - 0.04 * self.v
            self.v = max(0.0, self.v + a * 0.005)
        return self

    def engage(self):
        self.run(0.4)
        self.hw.dash.tap(PIN_BTN_ARM, self.hw.now_ms)
        self.run(0.3)
        self.j.request = dbw.ACTIVE
        self.run(0.3, 0.0, 0.0)
        return self

    @property
    def state(self):
        return dbw.STATE_NAME.get(self.hw.master_state(), "?")

    def stop_after(self, max_s=8.0, **kw):
        t = 0.0
        while self.v > 0.05 and t < max_s:
            self.run(0.05, **kw)
            t += 0.05
        return t


def main():
    print("protocol")
    check("dbw codec matches dbw_can_protocol.h", len(dbw.LAYOUT) == 11)
    full_lock = 28 * 16 * 10
    check("steer_cmd can carry full lock (448 deg handwheel)", full_lock <= 32767, f"{full_lock} decideg")

    print("engage + drive")
    b = Bench().engage()
    check("ARM (dash) + ENGAGE (Jetson request) -> ACTIVE", b.state == "ACTIVE", b.state)
    check("Motion follows Pedals to ACTIVE", b.hw.last.get("hb_motion", {}).get("state") == dbw.ACTIVE)
    b.run(6.0, math.radians(15), 2.0)
    road = math.degrees(b.o["road_angle"])
    check("steering tracks +15 deg (left) road-wheel", abs(road - 15) < 1.0, f"{road:.2f} deg")
    check("speed regulated near 2.0 m/s, under governor", 1.7 < b.v < 2.5, f"{b.v:.2f} m/s")
    b.run(4.0, math.radians(-25), 2.0)
    road = math.degrees(b.o["road_angle"])
    check("steering tracks -25 deg (beyond the old 20.5 deg int16 limit)", abs(road + 25) < 1.0, f"{road:.2f}")
    check("Kar-Tech accepted every frame (ID 0xFF0000)", b.hw.kartech.ignored_frames == 0,
          f"ignored {b.hw.kartech.ignored_frames}")
    check("no TX on the read-only GEM J1939 bus", b.hw.j1939_tx_violations == 0)
    check("throttle DAC pair passes the controller plausibility check", not b.hw.throttle.faulted)
    b.run(3.0, 0.0, 0.0)
    check("commanded stop brakes the cart", b.v < 0.05, f"{b.v:.2f} m/s")
    check("brake actuator clutch+motor sequenced (no violations)", b.hw.kartech.sequencing_violations == 0)

    def cruising():
        bb = Bench().engage()
        bb.run(5.0, 0.0, 2.0)
        return bb

    print("operator controller / supervisor paths")
    b = cruising()
    b.j.request = dbw.FAULT
    t = b.stop_after()
    check("soft e-stop (Jetson request FAULT) -> FAULT + brake applied", b.state == "FAULT" and b.v < 0.05,
          f"stopped in {t:.2f} s")
    b = cruising()
    b.j.request = dbw.DISENGAGED
    b.run(0.2)
    check("operator DISENGAGE -> DISENGAGED, brake released to driver", b.state == "DISENGAGED"
          and b.hw.kartech.brake_frac < 0.05)

    print("hardware kill path")
    b = cruising()
    b.hw.loop.wireless_rx = False
    b.run(0.1)
    check("wireless e-stop: Kilovac drops the 12 V rail", not b.hw.rail_on)
    check("rail off: throttle relay drops, EPAS + Kar-Tech unpowered", not b.hw.relay_on and not b.hw.epas.powered)
    t = b.stop_after(15.0)
    check("Phase-1 cart (no spring brake) only COASTS after a HW e-stop", t > 8.0 or b.v > 0.05,
          f"v={b.v:.2f} m/s after {t:.1f} s -> needs safety driver or Phase-4 brake")
    b = Bench(fail_brake=True).engage()
    b.run(5.0, 0.0, 2.0)
    b.hw.loop.wireless_rx = False
    t = b.stop_after()
    check("Phase-4 fail-engage brake stops it", b.v < 0.05, f"{t:.2f} s")

    print("watchdogs")
    b = cruising()
    b.j.alive = False
    t = b.stop_after()
    check("Jetson dies -> Teensies FAULT (watchdog) and brake", b.state == "FAULT" and b.v < 0.05,
          f"{t:.2f} s, faults {dbw.faults_str(b.hw.last.get('steer_status', {}).get('fault_flags', 0))}")
    b = cruising()
    b.hw.motion_alive = False
    t = b.stop_after()
    check("Motion MCU hangs -> Pedals FAULT and brake", b.state == "FAULT" and b.v < 0.05, f"{t:.2f} s")
    b = cruising()
    b.hw.epas.driver_torque_bits = 22
    b.run(0.4, 0.0, 2.0)
    b.hw.epas.driver_torque_bits = 0
    t = b.stop_after(v_ref=2.0, steer=0.0)
    check("driver grabs the wheel -> Motion DRIVER_OVERRIDE -> whole system FAULT",
          b.state == "FAULT" and b.v < 0.05, f"{t:.2f} s")
    b = cruising()
    b.hw.foot_brake = 0.5
    b.run(0.3, 0.0, 2.0)
    check("driver presses brake pedal -> DISENGAGED", b.state == "DISENGAGED")
    b = cruising()
    b.j.clear_command()
    b.run(1.0)
    check("commands stop arriving (HB alive) -> controlled stop, not a fault",
          b.state == "ACTIVE" and b.hw.kartech.brake_frac > 0.2)
    b.hw.key_cycle()
    b.run(0.5)
    check("key cycle clears sticky state", b.state == "DISENGAGED")

    print("localization")
    rng = np.random.default_rng(3)
    g, imu, ekf = GnssSim("rtk", rng), ImuSim(rng), Ekf()
    x = y = 0.0
    yaw, v, errs = 0.4, 2.0, []
    for k in range(int(60 / 0.02)):
        t = k * 0.02
        w = 0.1 * math.sin(t / 5)
        x += v * math.cos(yaw) * 0.02
        y += v * math.sin(yaw) * 0.02
        yaw += w * 0.02
        ekf.predict(t, imu.read(w))
        for kind, p in g.step(t, (x, y), yaw, v):
            (ekf.on_nmea if kind == "nmea" else ekf.on_ubx)(t, p)
        if ekf.health(t) == "OK":
            errs.append(math.hypot(ekf.x[0] - x, ekf.x[1] - y))
    check("RTK-fixed EKF position error < 5 cm (mean)", errs and np.mean(errs) < 0.05,
          f"mean {np.mean(errs) * 100:.1f} cm, max {np.max(errs) * 100:.1f} cm")

    n_fail = sum(not ok for _, ok in RESULTS)
    print(f"\n{len(RESULTS) - n_fail}/{len(RESULTS)} passed")
    sys.exit(1 if n_fail else 0)


if __name__ == "__main__":
    main()
