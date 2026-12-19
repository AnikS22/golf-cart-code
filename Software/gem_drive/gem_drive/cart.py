"""The cart runtime: one camera + GPS route -> camera model -> supervisor -> DBW CAN.

Runs on the Jetson. Same modules, same order of operations as the sim's
whole-system loop (Sim/sidewalk_sim/gemsys/run_system.py), so what was tested
against the real firmware in SIL is what drives the cart:

    GNSS (u-blox serial) ──► EKF ──► pose + health ─┐
    camera ─► OneCamera warp ─► camera model(s) ─────┼─► Autonomy ─► (steer, speed)
    F710 gamepad ─► OperatorInput ───────────────────┴─► Supervisor ─► request + command
                                                          JetsonDBW ─► can0 ─► Teensies

Modes
  --shadow       listen only: nothing is ever sent on CAN (not even the heartbeat).
                 The model runs on the live camera while a human drives; the log and
                 video show what it would have done. FIRST thing to run on the cart.
  --replay F     camera from a video file, no CAN, no gamepad: desk test anywhere.
  (default)      drive: heartbeat + commands on can0. Needs the dash ARM button,
                 then X on the pad to engage, and RB held (deadman) to move.

    python -m gem_drive.cart --mission campus_loop.json --camera-calib front_cam.json \\
        --weights models/sidewalk_r2.onnx --shadow

The Teensies keep every hard gate (state machine, watchdogs, brake pedal / wheel
override, 5 mph throttle cap) and the hardware E-stop loop is the kill path. Nothing
here can override those.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from . import protocol as dbw
from .autonomy import Autonomy, SensorFrame
from .camera import CameraCalib, OneCamera
from .dbw import JetsonDBW
from .localization import Ekf
from .gamepad import JoystickOperator, NoOperator
from .spec import GEM
from .supervisor import CartHumanActions, Supervisor

LOOP_HZ = 100
FRAME_MAX_AGE_S = 0.3      # older camera frame -> no autonomy command (supervisor holds)
LOG_HZ = 10


class NullBus:
    """No CAN at all (replay): JetsonDBW talks into the void, master state stays unknown."""
    @property
    def now_ms(self):
        return int(time.monotonic() * 1000)

    def jetson_send(self, can_id, data):
        pass

    def jetson_recv(self):
        return []


class CartRuntime:
    """All the parts, one tick at a time. Every I/O object is injected, so tests can
    drive it with SIL firmware, recorded video and simulated GNSS."""

    def __init__(self, mission, calib, weights, bus, camera, gnss, operator, actions=None,
                 policy_hz=5.0, road_weights=None, log_dir=None, video=True, deadman_required=True,
                 clock=time.time):
        self.clock = clock
        self.bus, self.camera, self.gnss, self.op = bus, camera, gnss, operator
        self.actions = actions or CartHumanActions(self.event)
        self.cam = OneCamera(calib)
        cover, notes = self.cam.coverage()
        self.events = []
        for n in notes:
            self.event(f"camera: {n}")
        self.jetson = JetsonDBW(bus)
        self.ekf = Ekf()
        self.sup = Supervisor(deadman_required=deadman_required)
        self.auto = Autonomy(mission, weights, hz=policy_hz, frame_skip=1, road_weights=road_weights)
        self.policy_dt = 1.0 / policy_hz
        self.next_policy = 0.0
        self.next_log = 0.0
        self.dec = None
        self.last_frame_n = -1
        self.cmd = None
        self.req = dbw.DISENGAGED
        self.reason = ""
        self.policy_ms = 0.0
        self.log_dir = Path(log_dir) if log_dir else None
        self.logf = self.vid = None
        if self.log_dir:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            (self.log_dir / "mission.json").write_text(json.dumps(mission, indent=1))
            self.logf = open(self.log_dir / "log.jsonl", "w")
            if video:
                self.vid = cv2.VideoWriter(str(self.log_dir / "dash.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                           policy_hz, (1024, 512 + 96))
        self.event(f"model: {self.auto.models['sidewalk'].name}")

    def event(self, txt):
        t = self.clock()
        self.events.append((t, txt))
        print(f"[{time.strftime('%H:%M:%S')}] {txt}", file=sys.stderr, flush=True)

    # ------------------------------------------------------------------ one loop
    def tick(self):
        t = self.clock()
        J = self.jetson

        # ---- localization: GNSS messages, wheel speed, yaw rate ----
        meas = J.steer_meas()
        v_wheel = J.speed_mps()
        v = float(self.ekf.x[3]) if self.ekf.initialised else (v_wheel or 0.0)
        # no IMU wired yet: kinematic yaw rate from the measured steering (EKF estimates the bias)
        yaw_rate = v * math.tan(meas or 0.0) / GEM.wheelbase
        self.ekf.predict(t, yaw_rate)
        for _, kind, payload in self.gnss.poll() if self.gnss else ():
            if kind == "nmea":
                self.ekf.on_nmea(t, payload)
            else:
                self.ekf.on_ubx(t, payload)
        if v_wheel is not None and "vehicle_state" in J.rx_ms and J.rx_ms["vehicle_state"] != getattr(self, "_vs_ms", -1):
            self._vs_ms = J.rx_ms["vehicle_state"]
            self.ekf.on_wheel_speed(v_wheel)
        ex, ey, eyaw, ev = self.ekf.pose()
        health = self.ekf.health(t)
        v_est = ev if self.ekf.initialised else (v_wheel or 0.0)

        # ---- camera model at policy rate ----
        if t >= self.next_policy:
            self.next_policy = max(self.next_policy + self.policy_dt, t - self.policy_dt)
            frame, _, n = self.camera.latest()
            if frame is not None and n != self.last_frame_n and self.camera.age() < FRAME_MAX_AGE_S:
                self.last_frame_n = n
                t0 = time.perf_counter()
                yn, yw, warped = self.cam.yuv(frame)
                self.dec = self.auto.step(SensorFrame(t, yn, yw, v_est, meas or 0.0, (ex, ey, eyaw), health))
                self.policy_ms = (time.perf_counter() - t0) * 1000
                self.dec.t = t
                if self.vid is not None:
                    self.vid.write(self._dash(warped, health, v_est))
        auto_cmd = None
        if self.dec is not None and t - self.dec.t < FRAME_MAX_AGE_S + self.policy_dt:
            auto_cmd = (self.dec.road_angle, self.dec.v_target)

        # ---- operator + supervisor ----
        inp = self.op.poll(t)
        master = J.master_state()
        ev_before = len(self.sup.events)
        self.req, self.cmd, self.reason = self.sup.update(t, inp, master if master is not None else dbw.DISENGAGED,
                                                          health, auto_cmd, v_est, self.actions)
        for et, txt in self.sup.events[ev_before:]:
            self.event(f"supervisor: {txt}")
        J.request = self.req
        if self.cmd is None:
            J.clear_command()
        else:
            J.set_command(*self.cmd)

        # ---- DBW bus ----
        J.step(v_est)

        if t >= self.next_log:
            self.next_log = t + 1.0 / LOG_HZ
            self._log(t, master, health, v_est, inp)

    # ------------------------------------------------------------------ outputs
    def _log(self, t, master, health, v, inp):
        if not self.logf:
            return
        d = self.dec
        rec = dict(t=round(t, 3), master=dbw.STATE_NAME.get(master, None), sup=self.sup.mode, reason=self.reason,
                   req=dbw.STATE_NAME.get(self.req), health=health, fix_q=self.ekf.fix_q,
                   pose=[round(x, 3) for x in self.ekf.pose()], v=round(v, 3),
                   cmd=None if self.cmd is None else [round(self.cmd[0], 4), round(self.cmd[1], 3)],
                   out=self.jetson.out, deadman=inp.deadman, policy_ms=round(self.policy_ms, 1))
        if d is not None:
            rec["auto"] = dict(mode=d.mode, desire=d.desire, road_angle=round(d.road_angle, 4),
                               v_target=round(d.v_target, 3), reason=d.reason,
                               lead_prob=round(float(d.out.lead_prob[0]), 3),
                               sigma_y=round(d.flags.get("plan_sigma_y", 0.0), 3))
        self.logf.write(json.dumps(rec) + "\n")

    def _dash(self, warped, health, v):
        from .viz import draw
        o = self.dec.out
        img = draw(warped["wide"], "wide", plan=o.plan, edges=o.edges, lead=o.lead, lead_prob=o.lead_prob)
        # calibration aid: with the right pitch/roll the true horizon lies on this line
        cv2.line(img, (0, 152), (511, 152), (255, 0, 255), 1)
        nar = draw(warped["narrow"], "narrow", plan=o.plan, edges=o.edges, lead=o.lead, lead_prob=o.lead_prob)
        top = np.concatenate([img, nar], 1)
        top = cv2.resize(top, (1024, 256 * 2))
        bar = np.zeros((96, 1024, 3), np.uint8)
        d = self.dec
        lines = [f"{d.mode}  desire={d.desire}  steer={math.degrees(d.road_angle):+5.1f} deg  "
                 f"v_tgt={d.v_target / 0.44704:4.1f} mph  v={v / 0.44704:4.1f} mph",
                 f"{d.reason}",
                 f"sup={self.sup.mode} ({self.reason})  loc={health}  policy {self.policy_ms:.0f} ms"]
        for i, s in enumerate(lines):
            cv2.putText(bar, s[:110], (8, 26 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
        return np.concatenate([top, bar], 0)

    def close(self):
        if self.logf:
            self.logf.close()
        if self.vid is not None:
            self.vid.release()


# ---------------------------------------------------------------------- CLI
def main(argv=None):
    from .hwio import Camera, SerialGnss, SocketCanBus

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mission", required=True, help="route JSON: {waypoints:[{lat,lon,surface}]} (gem_drive.mission)")
    ap.add_argument("--camera-calib", required=True, help="camera JSON (gem_drive.calibrate)")
    ap.add_argument("--weights", required=True, help="sidewalk model: .onnx (cart) or .pt (dev)")
    ap.add_argument("--road-weights", default=None, help="road model (default: comma stock)")
    ap.add_argument("--camera", default="/dev/video0", help="V4L2 device, or a video file for --replay")
    ap.add_argument("--replay", action="store_true", help="camera from a file; no CAN, no GNSS, no pad")
    ap.add_argument("--shadow", action="store_true", help="listen-only CAN: never transmit")
    ap.add_argument("--can", default="can0")
    ap.add_argument("--gnss", default="/dev/ttyACM0", help="rover F9P port (NMEA)")
    ap.add_argument("--gnss-heading", default=None, help="moving-base F9P port (UBX RELPOSNED), if separate")
    ap.add_argument("--ntrip", default=None, help="JSON file {host,port,mountpoint,user,password}")
    ap.add_argument("--js", default="/dev/input/js0")
    ap.add_argument("--policy-hz", type=float, default=5.0, help="must match training (5 Hz)")
    ap.add_argument("--log", default="runs", help="log root (one folder per run)")
    ap.add_argument("--no-video", action="store_true")
    a = ap.parse_args(argv)

    mission = json.loads(Path(a.mission).read_text())
    calib = CameraCalib.load(a.camera_calib)
    log_dir = Path(a.log) / time.strftime("%Y%m%d-%H%M%S")

    if a.replay:
        bus, gnss, op = NullBus(), None, NoOperator()
    else:
        bus = SocketCanBus(a.can, listen_only=a.shadow)
        if not a.shadow and bus.other_heartbeat_present():
            raise SystemExit("another node is already sending JETSON_HEARTBEAT 0x100 on "
                             f"{a.can} (gem_dbw_bridge / teleop?). Stop it first: one owner per bus.")
        ntrip = json.loads(Path(a.ntrip).read_text()) if a.ntrip else None
        gnss = SerialGnss(a.gnss, a.gnss_heading, ntrip=ntrip)
        op = NoOperator() if a.shadow else JoystickOperator(a.js)
    cam = Camera(a.camera, calib.width, calib.height)

    rt = CartRuntime(mission, calib, a.weights, bus, cam, gnss, op, policy_hz=a.policy_hz,
                     road_weights=a.road_weights, log_dir=log_dir, video=not a.no_video)
    rt.event(f"logging to {log_dir}  ({'REPLAY' if a.replay else 'SHADOW (no TX)' if a.shadow else 'DRIVE'})")
    period = 1.0 / LOOP_HZ
    try:
        nxt = time.monotonic()
        while not (a.replay and cam.eof):
            rt.tick()
            nxt += period
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        rt.close()
        cam.close()
        for x in (bus, gnss):
            if hasattr(x, "close"):
                x.close()
        rt.event("stopped")


if __name__ == "__main__":
    main()
