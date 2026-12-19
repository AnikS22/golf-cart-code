#!/usr/bin/env python3
"""End-to-end test of the CART program (gem_drive.cart.CartRuntime) against the real
Teensy firmware (SIL), before anything is flashed or driven.

Everything above the CAN bus is the code the Jetson runs: OneCamera warp, the exported
ONNX sidewalk model, Autonomy, EKF on NMEA/UBX, Supervisor, JetsonDBW. Below it are the
Motion + Pedals firmwares compiled for the host, with the EPAS18 / Kar-Tech / GEM
controller models (gemsys.hardware). The cart moves on a simple kinematic plant and the
GNSS receivers are simulated (RTK profile); camera frames are 1080p renders replayed.

  .venv/bin/python -m gemsys.test_cart_runtime [--weights models/sidewalk_r2.onnx]
"""
import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from gem_drive import protocol as dbw
from gem_drive.camera import CameraCalib
from gem_drive.cart import CartRuntime
from gem_drive.spec import GEM

from .gnss import GnssSim
from .hardware import CartHardware
from .operator import ScriptedOperator

HERE = Path(__file__).resolve().parents[1]
TICK_S = 0.01


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class ReplayCamera:
    """Recorded 1080p frames at 20 Hz on the virtual clock."""

    def __init__(self, clock, frames):
        self.clock, self.frames = clock, frames

    def latest(self):
        n = int((self.clock.t - 1000.0) * 20)
        return self.frames[(n // 20) % len(self.frames)], self.clock.t, n

    def age(self):
        return 0.0


class SimGnss:
    def __init__(self, clock, plant):
        self.clock, self.plant = clock, plant
        self.sim = GnssSim("rtk", np.random.default_rng(0))

    def poll(self):
        p = self.plant
        return [(self.clock.t, k, pl) for k, pl in self.sim.step(self.clock.t - 1000.0, np.array([p.x, p.y]),
                                                                  p.yaw, p.v)]


class Plant:
    """Kinematic bicycle + first-order longitudinal response to what the firmware outputs."""

    def __init__(self):
        self.x = self.y = 0.0
        self.yaw = math.radians(30)
        self.v = 0.0

    def step(self, o, dt):
        a = -min(1.0, o["brake"] * 3.0 / 2.9) * 2.9 if o["brake"] > 0.02 else o["a_drive"]
        self.v = max(0.0, self.v + a * dt)
        self.yaw += self.v * math.tan(o["road_angle"]) / GEM.wheelbase * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt


def mission_ahead(plant, length=120.0, every=5.0):
    from gem_drive.gnss import enu_to_geodetic
    wps = []
    for s in np.arange(0, length, every):
        lat, lon, _ = enu_to_geodetic(plant.x + s * math.cos(plant.yaw), plant.y + s * math.sin(plant.yaw))
        wps.append(dict(lat=lat, lon=lon, surface="sidewalk"))
    return dict(waypoints=wps)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=str(HERE / "models" / "sidewalk_r2.onnx"))
    ap.add_argument("--seconds", type=float, default=30.0)
    a = ap.parse_args()
    if a.weights and not Path(a.weights).exists():
        print(f"note: {a.weights} not found (weights are not in git) -> using comma's stock model")
        a.weights = None

    frames = [cv2.imread(str(p)) for p in sorted((HERE / "sil" / "testdata").glob("phys_*.jpg"))]
    assert frames, "no test frames in sil/testdata"
    clock, plant = Clock(), Plant()
    hw = CartHardware()
    ops = [(1.0, "arm"), (1.5, "engage"), (a.seconds - 6.0, "estop")]
    op = ScriptedOperator([(1000.0 + t, act) for t, act in ops], deadman=True)
    log_dir = HERE / "out" / "test_cart_runtime" / time.strftime("%Y%m%d-%H%M%S")
    rt = CartRuntime(mission_ahead(plant), CameraCalib.pinhole(1920, 1080, 73.0), a.weights, hw,
                     ReplayCamera(clock, frames), SimGnss(clock, plant), op, actions=hw, log_dir=log_dir,
                     clock=clock)

    trace = []
    while clock.t - 1000.0 < a.seconds:
        rt.tick()
        o = None
        for _ in range(int(TICK_S * 1000 / 5)):
            o = hw.step(plant.v, 5)
        plant.step(o, TICK_S)
        clock.t += TICK_S
        trace.append(dict(t=clock.t - 1000.0, master=hw.master_state(), health=rt.ekf.health(clock.t),
                          v=plant.v, thr=rt.jetson.out["throttle"], brk=o["brake"], road=o["road_angle"],
                          cmd=rt.cmd, sup=rt.sup.mode, dec=rt.dec, reason=rt.reason,
                          faults=hw.status().get("fault_flags", 0) if hasattr(hw, "status") else 0))
    rt.close()

    def first(pred):
        return next((r for r in trace if pred(r)), None)

    t_estop = a.seconds - 6.0
    pre = [r for r in trace if r["t"] < t_estop]
    act = first(lambda r: r["master"] == dbw.ACTIVE)
    ok_loc = first(lambda r: r["health"] == "OK")
    moving = first(lambda r: r["v"] > 0.3 and r["sup"] == "AUTO")
    faulted_early = [r for r in pre if r["master"] == dbw.FAULT]
    fault = first(lambda r: r["t"] >= t_estop and r["master"] == dbw.FAULT)
    braked = first(lambda r: r["t"] >= t_estop and r["brk"] > 0.5)
    # tracking once a command has held (replayed frames change scene every second, so the
    # command steps; the column is rate-limited to 34 deg/s road wheel by design)
    steer_follow = []
    for i, r in enumerate(pre):
        if r["cmd"] is None or r["sup"] != "AUTO" or i < 60:
            continue
        win = [q["cmd"][0] for q in pre[i - 60:i + 1] if q["cmd"] is not None]
        if len(win) == 61 and max(win) - min(win) < math.radians(0.5):
            steer_follow.append(abs(r["road"] - r["cmd"][0]))
    decs = [r["dec"] for r in pre if r["dec"] is not None]

    checks = [
        ("heartbeat accepted: no FAULT before the e-stop", not faulted_early,
         f"first fault at {faulted_early[0]['t']:.2f}s" if faulted_early else ""),
        ("dash ARM + pad ENGAGE -> ACTIVE", act is not None, f"at {act['t']:.2f}s" if act else ""),
        ("EKF on simulated F9P NMEA/UBX reaches OK (RTK fixed)", ok_loc is not None,
         f"at {ok_loc['t']:.1f}s" if ok_loc else ""),
        ("camera model runs on the warped 1080p frames", len(decs) > 0,
         f"{rt.auto.models['sidewalk'].name}, last v_target {decs[-1].v_target:.2f} m/s" if decs else ""),
        ("autonomy drives the cart through the firmware (v > 0.3 m/s in AUTO)", moving is not None,
         f"at {moving['t']:.1f}s, max v {max(r['v'] for r in pre):.2f} m/s" if moving else
         f"reasons: {sorted(set(r['reason'] for r in pre))[:4]}"),
        ("EPAS follows the model's steering once a command holds 0.6 s (median err < 1.5 deg)",
         bool(steer_follow) and math.degrees(float(np.median(steer_follow))) < 1.5,
         f"median {math.degrees(float(np.median(steer_follow))):.2f} deg" if steer_follow else "no samples"),
        ("pad SOFT E-STOP -> Teensies FAULT within 0.3 s", fault is not None and fault["t"] - t_estop < 0.3,
         f"{fault['t'] - t_estop:.2f}s" if fault else ""),
        ("FAULT applies the brake (fail-to-applied)", braked is not None,
         f"{braked['t'] - t_estop:.2f}s" if braked else ""),
        ("run log + dash video written", (log_dir / "log.jsonl").stat().st_size > 0 and
         (log_dir / "dash.mp4").exists(), str(log_dir)),
    ]
    npass = 0
    for name, ok, info in checks:
        npass += bool(ok)
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}  {('(' + info + ')') if info else ''}")
    print(f"\n{npass}/{len(checks)} passed")
    hw.close()
    sys.exit(0 if npass == len(checks) else 1)


if __name__ == "__main__":
    main()
