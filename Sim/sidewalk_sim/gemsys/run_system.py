#!/usr/bin/env python3
"""Whole-system simulation of the GEM E4: world + sensors + localization + autonomy +
supervisor + operator controller + the REAL Teensy firmware + simulated actuators.

  MetaUrban world (sidewalks, crosswalks, furniture, pedestrians)
     │ truth pose
     ├──► GNSS sim (dual ZED-F9P: NMEA GGA/RMC/GST + UBX RELPOSNED) ─┐
     ├──► IMU sim (yaw rate) ───────────────────────────────────────┤
     │                         J1939 wheel speed (via Pedals) ──────┤
     │                                                              ▼
     │                                      EKF (gemsys/localization.py)
     │                                                              │ est. pose + health
     │ front cameras (comma model frames) ─► Autonomy (gemsys/autonomy.py):
     │  GPS mission (lat/lon + surface) ─► desire/mode ─►  sidewalk model (fine-tuned comma)
     │                                                     road model (stock comma)
     │                                                              │ steer, v_ref
     │  (--driver teacher: PRIVILEGED ground-truth expert, for comparison only)
     │  Operator pad/keys/script ─► Supervisor (operator is master) ┤
     │                                                              ▼
     │                          Jetson DBW node (HB + cmds + speed controller)
     │                                                              │ DBW CAN 500k
     │                       Motion Teensy (real fw) ◄──────────────┼──► Pedals Teensy (real fw)
     │                          │ EPAS CAN                               │ Kar-Tech CAN │ DAC+relay │ J1939
     │                       EPAS18 model                         Kar-Tech model   throttle    GEM VCU
     │                          └──────────── road-wheel angle, drive/brake ──────────┘
     └◄──────────────────────────────── Bullet vehicle dynamics ◄─────────────────────┘

Usage
  .venv/bin/python -m gemsys.run_system --env campus_core --scenario nominal --video
  .venv/bin/python -m gemsys.run_system --suite                 # every scenario x a few envs
  .venv/bin/python -m gemsys.run_system --live                  # drive it with your gamepad
  .venv/bin/python -m gemsys.run_system --list
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from gemsw.base_config import base_config
from gemsw.cart import GEM, register_gem_ego
from gemsw.cart_map import CartMap
from gemsw.controller import ExpertDriver
from gemsw.peds import PedestrianSim
from gemsw.run import IMG_H, IMG_W, TopDown, grab, mount_cameras, plan_route

from . import dbw
from .environments import ENVIRONMENTS, canopy_raster, seeds_for
from .gnss import GnssSim, ImuSim, enu_to_geodetic, geodetic_to_enu
from .hardware import CartHardware
from .jetson import JetsonDBW
from .localization import Ekf
from .operator import GamepadOperator, KeyboardOperator, ScriptedOperator
from .scenarios import SCENARIOS
from .supervisor import Supervisor

ROOT = Path(__file__).resolve().parent.parent
MAX_STEER = math.radians(GEM.max_steer_deg)
HW_TICK_MS = 5


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--env", default="campus_core", choices=sorted(ENVIRONMENTS))
    ap.add_argument("--scenario", default="nominal", choices=sorted(SCENARIOS))
    ap.add_argument("--episodes", type=int, default=1)
    ap.add_argument("--seed", type=int, default=0, help="first seed to search from")
    ap.add_argument("--gnss", default=None, help="override the environment's GNSS profile")
    ap.add_argument("--video", action="store_true", help="out/system/<run>/ep.mp4: top-down + HUD")
    ap.add_argument("--camera", action="store_true", help="add the wide dashcam to the video (slower)")
    ap.add_argument("--no-overlay", action="store_true", help="dashcam without the model-output overlay")
    ap.add_argument("--gt-overlay", action="store_true",
                    help="ALSO tint the dashcam with the ground-truth map (debug; the stack never sees it)")
    ap.add_argument("--driver", choices=["model", "teacher"], default="model",
                    help="model = camera-only stack (deployable); teacher = privileged ground-truth expert")
    ap.add_argument("--one-camera", nargs="?", const="pinhole73", default=None,
                    help="drive from ONE physical camera warped by gem_drive.camera (the cart path): "
                         "a calibration JSON, or default 1920x1080 73 deg pinhole")
    ap.add_argument("--weights", default=None, help="sidewalk model weights (default: newest models/sidewalk_*.pt)")
    ap.add_argument("--policy-hz", type=float, default=5.0, help="camera model rate in sim (cart: 20 Hz)")
    ap.add_argument("--live", action="store_true", help="real-time window; operator = gamepad (or keyboard)")
    ap.add_argument("--keyboard", action="store_true", help="--live with the keyboard even if a pad is present")
    ap.add_argument("--safety-driver", action="store_true",
                    help="Phase-1: a human foot-brakes 1.0 s after the cart leaves ACTIVE while moving")
    ap.add_argument("--no-deadman", action="store_true", help="autonomy does not require the deadman held")
    ap.add_argument("--suite", action="store_true", help="run every scenario on a set of environments")
    ap.add_argument("--list", action="store_true")
    return ap.parse_args()


def make_env(env_cfg, n_seeds, want_cam):
    from . import camrig
    register_gem_ego()
    from metaurban import SidewalkStaticMetaUrbanEnv
    from metaurban.component.sensors.rgb_camera import RGBCamera
    from metaurban.obs.state_obs import LidarStateObservation
    m = env_cfg["map"]
    cfg = base_config(seed_count=n_seeds)
    cfg.update(map=int(m) if str(m).isdigit() else m, start_seed=0, object_density=env_cfg["objects"],
               use_render=False, norm_pixel=False, image_observation=want_cam,
               agent_observation=LidarStateObservation, window_size=(64, 64),
               sensors=camrig.sensors_cfg(), horizon=100000, decision_repeat=2)
    cfg["vehicle_config"].update(image_source="wide", max_steering=GEM.max_steer_deg,
                                 max_speed_km_h=GEM.vmax_lsv * 3.6, max_engine_force=GEM.sim_engine_force,
                                 max_brake_force=GEM.sim_brake_force)
    return SidewalkStaticMetaUrbanEnv(cfg)


# ---------------------------------------------------------------- mission (GPS waypoints)
def make_mission(path, every_m=5.0):
    """The route a dispatcher would send: lat/lon waypoints (WGS84) along a feasible path."""
    s = path[:, 4]
    idx = sorted(set(np.searchsorted(s, np.arange(0, s[-1], every_m)).tolist() + [len(path) - 1]))
    wps = []
    for i in idx:
        lat, lon, _ = enu_to_geodetic(path[i, 0], path[i, 1])
        wps.append(dict(lat=round(lat, 8), lon=round(lon, 8)))
    return dict(frame="WGS84", datum_note="sim world (x=E, y=N) anchored at gnss.DATUM", waypoints=wps)


class Navigator:
    """GPS mission -> legal path from the CURRENT ESTIMATED pose -> ExpertDriver."""

    def __init__(self, cmap, mission):
        self.cmap = cmap
        self.goal_xy = geodetic_to_enu(mission["waypoints"][-1]["lat"], mission["waypoints"][-1]["lon"])[:2]
        self.path = None
        self.drv = None
        self.status = "waiting for localization"
        self.replans = 0
        self.last_try = -1e9

    def plan(self, est_rear, goal_pose):
        from gemsw.cart_map import HybridAStar, densify
        raw = HybridAStar(self.cmap).plan(est_rear, goal_pose, max_iter=60000)
        if raw is None or len(raw) < 4:
            self.status = "no path"
            return False
        self.path = densify(raw)
        # EPAS column slew (plant.EpasEcu.rate_max 540 deg/s handwheel / 16) -> road rad/s
        self.drv = ExpertDriver(self.path, steer_rate_max=math.radians(540 / 16))
        self.status = "tracking"
        return True


# ---------------------------------------------------------------- HUD
STATE_COL = {"ACTIVE": (60, 200, 60), "ARMED": (0, 200, 255), "DISENGAGED": (180, 180, 180),
             "FAULT": (40, 40, 255), "?": (120, 120, 120)}
HEALTH_COL = {"OK": (60, 200, 60), "DEGRADED": (0, 200, 255), "LOST": (40, 40, 255)}
FIXQ = {0: "NO FIX", 1: "SINGLE", 2: "DGNSS", 4: "RTK FIX", 5: "RTK FLOAT"}


def hud(sysm, w=360, h=IMG_H):
    img = np.full((h, w, 3), 24, np.uint8)
    st = sysm.hw.status()
    put = lambda y, txt, col=(230, 230, 230), sc=0.45: cv2.putText(img, txt, (8, y), cv2.FONT_HERSHEY_SIMPLEX,
                                                                  sc, col, 1, cv2.LINE_AA)
    put(20, f"FIRMWARE  {st['master']}", STATE_COL.get(st["master"], (200, 200, 200)), 0.6)
    put(40, f"motion {st['motion']}  faults {st['faults']}")
    put(60, f"SUPERVISOR {sysm.sup.mode}: {sysm.reason}", (255, 220, 150))
    op = sysm.last_op
    put(80, f"operator {op.source}  deadman {'HELD' if op.deadman else 'up'}  link {'ok' if op.link_ok else 'LOST'}",
        (60, 200, 60) if op.deadman and op.link_ok else (0, 160, 255))
    put(100, f"E-stop loop {'CLOSED' if sysm.hw.loop.loop_closed else 'OPEN'}   12V rail {'on' if st['rail'] else 'OFF'}",
        (60, 200, 60) if st["rail"] else (40, 40, 255))
    hl = sysm.ekf.health(sysm.t)
    put(124, f"GNSS {FIXQ.get(sysm.ekf.fix_q, '?')}  loc {hl}  sigma {sysm.ekf.pos_sigma:.2f} m",
        HEALTH_COL[hl])
    put(144, f"loc error (truth) {sysm.loc_err:.2f} m")
    j = sysm.jetson.out
    put(166, f"speed {sysm.v * 2.237:4.1f} mph  v_ref {sysm.v_ref * 2.237:4.1f}")
    put(186, f"steer cmd {math.degrees(sysm.cmd_road):+5.1f}  actual {math.degrees(sysm.act_road):+5.1f} deg")
    put(206, f"throttle {j['throttle']:4d}  brake {j['brake']:4d} permil   rod {sysm.hw.kartech.brake_frac:.2f}")
    for k, (t, e) in enumerate(sysm.sup.events[-2:]):
        put(228 + 18 * k, f"{t:6.1f}s {e}"[:44], (170, 170, 255), 0.42)
    return img


class SysTopDown(TopDown):
    def __init__(self, cmap, path, canopy, px_per_m=8, view_m=40):
        super().__init__(cmap, path, px_per_m, view_m)
        # tint tree/building canopy (GNSS-obstructed sky) green
        f = self.f
        H, W = self.base.shape[:2]
        ys, xs = np.mgrid[0:H, 0:W]
        wx = cmap.origin[0] + xs * f * cmap.res
        wy = cmap.origin[1] + ys * f * cmap.res
        c = np.vectorize(canopy)(wx, wy)
        self.base = (self.base * (1 - 0.35 * c[..., None]) + np.array([20, 90, 20]) * 0.35 * c[..., None]).astype(np.uint8)
        self.gnss_pts = []

    def draw_sys(self, pos, th, est, peds, reason):
        img = self.base.copy()
        for (x, y, q) in self.gnss_pts[-60:]:
            col = {4: (60, 220, 60), 5: (0, 200, 255), 2: (0, 120, 255), 1: (60, 60, 255)}.get(q, (128, 128, 128))
            cv2.circle(img, tuple(self._px((x, y)).astype(int)), 2, col, -1)
        for p, th_, col, fill in ((pos, th, (0, 200, 0), True), (est[:2], est[2], (255, 0, 255), False)):
            hl, hw = GEM.length / 2, GEM.width / 2
            c, s = math.cos(th_), math.sin(th_)
            rect = np.array([[p[0] + a * c - b * s, p[1] + a * s + b * c]
                             for a, b in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]])
            pts = self._px(rect).astype(np.int32)
            if fill:
                cv2.fillPoly(img, [pts], col)
            else:
                cv2.polylines(img, [pts], True, col, 1)
        for xy, vel, r in peds:
            cv2.circle(img, tuple(self._px(xy).astype(int)), max(2, int(r * self.k)), (0, 220, 255), -1)
        cx, cy = self._px(pos).astype(int)
        h = int(self.view * self.k / 2)
        pad = cv2.copyMakeBorder(img, h, h, h, h, cv2.BORDER_CONSTANT, value=(20, 20, 20))
        crop = cv2.flip(pad[cy:cy + 2 * h, cx:cx + 2 * h], 0)
        crop = cv2.resize(crop, (IMG_H, IMG_H))
        cv2.putText(crop, reason[:34], (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        return crop


# ---------------------------------------------------------------- one episode
class System:
    pass


def run_episode(env, seed, env_name, scen_name, args, out_dir, operator=None):
    ecfg, scen = ENVIRONMENTS[env_name], SCENARIOS[scen_name]
    rng = np.random.default_rng(seed)
    env.reset(seed=seed)
    agent = env.agent
    statics = list(env.engine.managers["asset_manager"].spawned_objects.values())
    cmap = CartMap(env.engine.current_map, statics, physics_world=env.engine.physics_world)
    r = plan_route(cmap, rng, ecfg["min_route"])
    if r is None:
        return {"seed": seed, "status": "no_route"}
    start, goal, ref_path = r
    mission = make_mission(ref_path)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "mission.json").write_text(json.dumps(mission, indent=1))

    hwb = GEM.wheelbase / 2
    agent.set_position((start[0] + hwb * math.cos(start[2]), start[1] + hwb * math.sin(start[2])))
    agent.set_heading_theta(start[2])
    agent.set_velocity([0, 0], 0)

    S = System()
    canopy_fn, _ = canopy_raster(statics, cmap)
    S.hw = CartHardware(log_dir=str(out_dir), fail_engage_brake=scen.get("fail_brake", False))
    S.jetson = JetsonDBW(S.hw)
    S.gnss = GnssSim(args.gnss or ecfg["gnss"], rng, canopy_fn)
    S.imu = ImuSim(rng)
    S.ekf = Ekf()
    S.sup = Supervisor(deadman_required=not args.no_deadman)
    S.nav = Navigator(cmap, mission)
    # PRIVILEGED scorer on the reference route: metrics only (cross-track, progress)
    scorer = ExpertDriver(ref_path)
    S.auto, S.dec, S.onecam = None, None, None
    if args.driver == "model":
        from .autonomy import Autonomy
        S.auto = Autonomy(mission, args.weights, hz=args.policy_hz, frame_skip=1)
        S.nav.status = f"camera model: {S.auto.models['sidewalk'].name}"
    policy_every = max(1, int(round(1.0 / (args.policy_hz * env.config["physics_world_step_size"]
                                          * env.config["decision_repeat"]))))
    op = operator or ScriptedOperator(scen["ops"])
    faults = sorted(scen["faults"], key=lambda f: f[0])
    peds = PedestrianSim(cmap, rng, route=ref_path, n_wander=ecfg["wanderers"], n_cross=ecfg["crossers"])
    peds.attach(env.engine)
    td = SysTopDown(cmap, ref_path, canopy_fn) if (args.video or args.live) else None
    dash = None
    want_cam = args.camera or args.driver == "model"
    if want_cam:
        from . import camrig, viz
        camrig.mount(env)
        if camrig.PHYS is not None:
            from gem_drive.camera import OneCamera
            S.onecam = OneCamera(camrig.PHYS)
        if args.gt_overlay:
            from .overlay import DashOverlay
            dash = DashOverlay(env, "wide")

    dt = env.config["physics_world_step_size"] * env.config["decision_repeat"]
    n_ticks = int(round(dt * 1000 / HW_TICK_MS))
    route_len = float(ref_path[-1, 4])
    max_t = route_len / 0.6 + 45
    vid = None
    if args.video:
        w = IMG_H + 360 + (IMG_W if want_cam else 0)
        vid = cv2.VideoWriter(str(out_dir / "ep.mp4"), cv2.VideoWriter_fourcc(*"avc1"), int(1 / dt), (w, IMG_H))

    S.t, S.v, S.v_ref, S.cmd_road, S.act_road, S.loc_err, S.reason = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, ""
    prev_yaw = float(agent.heading_theta)
    log = dict(t=[], loc_err=[], health=[], master=[], v=[], xte=[], legal=[], clear_static=[], clear_ped=[],
               steer_err=[], mode=[], cmd_road=[], act_road=[], truth=[], est=[], v_ref=[])
    status, collisions_ped, contacts = "timeout", 0, 0
    in_contact = set()
    event_t = scen["ops"][-1][0] if scen_name != "nominal" else None
    if scen["faults"]:
        event_t = scen["faults"][0][0]
    stop = dict(v_at_event=None, t_stop=None, dist=0.0)
    sd_since = None
    fault_i = 0
    wall0 = time.time()
    k = 0
    while S.t < max_t:
        pos = np.array(agent.position, float)
        yaw = float(agent.heading_theta)
        S.v = float(agent.speed)
        yaw_rate = ((yaw - prev_yaw + math.pi) % (2 * math.pi) - math.pi) / dt if k else 0.0
        prev_yaw = yaw

        # ---- sensors -> localization ----
        S.ekf.predict(S.t, S.imu.read(yaw_rate))
        for kind, payload in S.gnss.step(S.t, pos, yaw, S.v):
            if kind == "nmea":
                S.ekf.on_nmea(S.t, payload)
                if payload.startswith("$GNGGA") and td is not None:
                    from .gnss import parse_nmea
                    _, d = parse_nmea(payload)
                    if d["q"]:
                        e, n, _ = geodetic_to_enu(d["lat"], d["lon"])
                        td.gnss_pts.append((e, n, d["q"]))
            else:
                S.ekf.on_ubx(S.t, payload)
        vs = S.jetson.state.get("vehicle_state")
        if vs and k % 5 == 0:
            S.ekf.on_wheel_speed(vs["speed_mph_x100"] / 100 * 0.44704)
        ex, ey, eyaw, ev = S.ekf.pose()
        S.loc_err = math.hypot(ex - (pos[0]), ey - (pos[1])) if S.ekf.initialised else 99.0
        health = S.ekf.health(S.t)

        # ---- autonomy ----
        master = S.hw.master_state()
        auto_cmd = None
        if args.driver == "model":
            if k % policy_every == 0:
                from .autonomy import SensorFrame
                if S.onecam is not None:                        # the cart's camera path
                    yn, yw_, warped = S.onecam.yuv(camrig.grab_rgb(env, "phys"))
                    S.cam_bgr = warped["wide"]
                else:
                    S.cam_bgr = camrig.grab_rgb(env, "wide")
                    yn = camrig.bgr_to_yuv6(camrig.grab_rgb(env, "narrow"))
                ss = S.jetson.state.get("steer_status")
                meas = math.radians(ss["angle_decideg"] / 10.0) / 16.0 if ss is not None else 0.0
                S.dec = S.auto.step(SensorFrame(S.t, yn, camrig.bgr_to_yuv6(S.cam_bgr), ev if S.ekf.initialised
                                                else 0.0, meas, (ex, ey, eyaw), health))
            if S.dec is not None:
                auto_cmd = (S.dec.road_angle, S.dec.v_target)
        elif S.nav.drv is None and health == "OK" and master in (dbw.ARMED, dbw.ACTIVE) \
                and S.t - S.nav.last_try > 2.0:
            S.nav.last_try = S.t
            est_rear = (ex - hwb * math.cos(eyaw), ey - hwb * math.sin(eyaw), eyaw)
            S.nav.plan(est_rear, (S.nav.goal_xy[0], S.nav.goal_xy[1], goal[2]))
        obs_peds = peds.observations()          # ground truth: metrics + the PRIVILEGED teacher only
        if args.driver == "teacher" and S.nav.drv is not None:
            # delay compensation: the column needs ~0.3 s to follow a new command, so
            # track from where the cart WILL be (bicycle model, measured steering)
            ss = S.jetson.state.get("steer_status")
            meas = math.radians(ss["angle_decideg"] / 10.0) / 16.0 if ss is not None else 0.0
            px, py, pth = ex, ey, eyaw
            for _ in range(7):                                  # 7 x 0.05 s = 0.35 s
                rx, ry = px - hwb * math.cos(pth), py - hwb * math.sin(pth)
                rx += ev * math.cos(pth) * 0.05
                ry += ev * math.sin(pth) * 0.05
                pth += ev * math.tan(meas) / GEM.wheelbase * 0.05
                px, py = rx + hwb * math.cos(pth), ry + hwb * math.sin(pth)
            steer_n, _, v_tgt = S.nav.drv.act((px, py), pth, ev, obs_peds)
            # steering-lag gate: if the wheel (STEER_STATUS feedback) hasn't caught up
            # with the command, slow down until it does
            if ss is not None:
                lag = abs(steer_n * MAX_STEER - meas)
                v_tgt *= float(np.clip(1.0 - (lag - math.radians(4)) / math.radians(12), 0.15, 1.0))
            auto_cmd = (steer_n * MAX_STEER, v_tgt)

        # ---- operator + supervisor ----
        inp = op.poll(S.t)
        S.last_op = inp
        while fault_i < len(faults) and faults[fault_i][0] <= S.t:
            faults[fault_i][1](S)
            fault_i += 1
        req, cmd, S.reason = S.sup.update(S.t, inp, master, health, auto_cmd, ev, S.hw)
        S.jetson.request = req
        if cmd is None:
            S.jetson.clear_command()
            S.v_ref = 0.0
        else:
            S.cmd_road, S.v_ref = cmd
            S.jetson.set_command(cmd[0], cmd[1])

        # Phase-1 safety driver
        if args.safety_driver:
            if master != dbw.ACTIVE and S.v > 0.3 and S.sup.mode != "IDLE" or (master == dbw.FAULT and S.v > 0.3):
                sd_since = sd_since if sd_since is not None else S.t
                if S.t - sd_since > 1.0:
                    S.hw.foot_brake = 0.6
            elif S.v < 0.05:
                sd_since = None

        # ---- hardware (real firmware) ----
        for _ in range(n_ticks):
            o = S.hw.step(S.v, HW_TICK_MS)
            S.jetson.step(ev if S.ekf.initialised else S.v)
        S.act_road = o["road_angle"]
        if o["brake"] > 0.02:
            u = -min(1.0, o["brake"] * 3.0 / 2.9)
        else:
            u = min(1.0, o["a_drive"] / 1.35)
        _, _, _, _, info = env.step([float(np.clip(S.act_road / MAX_STEER, -1, 1)), u])
        scorer._nearest(pos - hwb * np.array([math.cos(yaw), math.sin(yaw)]))
        peds.step(dt, float(scorer.p[scorer.idx, 4]), pos)
        peds.sync()

        # ---- metrics (truth) ----
        c, s = math.cos(yaw), math.sin(yaw)
        cs = min(cmap.clearance_at((pos[0] + o_ * c, pos[1] + o_ * s)) for o_ in cmap.circle_offs) - cmap.circle_r
        cp = 99.0
        for jx, (xy, vel, rad) in enumerate(obs_peds):
            d = np.asarray(xy) - pos
            lx, ly = c * d[0] + s * d[1], -s * d[0] + c * d[1]
            dist = math.hypot(max(abs(lx) - GEM.length / 2, 0), max(abs(ly) - GEM.width / 2, 0)) - rad
            cp = min(cp, dist)
            if dist <= 0 and jx not in in_contact:
                if S.v > 0.3 and lx > 0:
                    collisions_ped += 1
                else:
                    contacts += 1
                in_contact.add(jx)
            elif dist > 0.3:
                in_contact.discard(jx)
        log["t"].append(S.t); log["loc_err"].append(S.loc_err); log["health"].append(health)
        log["master"].append(master); log["v"].append(S.v); log["mode"].append(S.sup.mode)
        log["xte"].append(scorer.cross_track(pos - hwb * np.array([c, s])))
        log["legal"].append(cmap.footprint_legal(pos[0], pos[1], yaw))
        log["clear_static"].append(cs); log["clear_ped"].append(cp)
        log["steer_err"].append(S.cmd_road - S.act_road if master == dbw.ACTIVE else 0.0)
        log["cmd_road"].append(S.cmd_road); log["act_road"].append(S.act_road); log["v_ref"].append(S.v_ref)
        log["truth"].append((pos[0], pos[1], yaw)); log["est"].append((ex, ey, eyaw))

        if event_t is not None and S.t >= event_t:
            if stop["v_at_event"] is None:
                stop["v_at_event"] = S.v
            if stop["t_stop"] is None:
                stop["dist"] += S.v * dt
                if S.v < 0.05:
                    stop["t_stop"] = S.t - event_t

        frame = None
        if td is not None:
            panel = [td.draw_sys(pos, yaw, (ex, ey, eyaw), obs_peds, S.reason), hud(S)]
            if want_cam:
                cam_img = S.cam_bgr if getattr(S, "cam_bgr", None) is not None else camrig.grab_rgb(env, "wide")
                if dash is not None:                         # ground-truth tint: debug view only
                    cam_img = dash.draw(cam_img, cmap, ref_path, scorer.idx, S.act_road, obs_peds)
                if S.dec is not None and S.dec.out is not None and not args.no_overlay:
                    o = S.dec.out
                    from .policy import X_IDXS
                    emask = (o.edges_std[..., 0] < 1.0) & (X_IDXS[None] < 35)
                    cam_img = viz.draw(cam_img, "wide", o.plan, o.edges, emask, o.lead, o.lead_prob)
                    for j, txt in enumerate((f"{S.dec.mode.upper()} MODEL  desire {S.dec.desire}",
                                             f"{S.dec.reason}"[:60],
                                             f"plan sigma_y {S.dec.flags.get('plan_sigma_y', 0):.2f} m")):
                        cv2.putText(cam_img, txt, (6, 16 + 16 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                                    (255, 255, 255), 1, cv2.LINE_AA)
                cv2.putText(cam_img, "what the MODEL sees + predicts", (6, IMG_H - 6), cv2.FONT_HERSHEY_SIMPLEX,
                            0.38, (200, 200, 200), 1, cv2.LINE_AA)
                panel.insert(0, cam_img)
            frame = np.hstack(panel)
            if vid is not None:
                vid.write(frame)
            if args.live:
                cv2.imshow("GEM E4 system sim", frame)
                key = cv2.waitKeyEx(1)
                if isinstance(op, KeyboardOperator):
                    op.key(key)
                if key in (ord("q"), ord("Q")):
                    status = "quit"
                    break
                lag = S.t - (time.time() - wall0)
                if lag > 0:
                    time.sleep(lag)

        if info.get("crash_building") or info.get("crash_object"):
            status = "crash_static"
            break
        if scorer.remaining < 2.5 and S.v < 0.3 and (args.driver == "model" or S.nav.drv is not None):
            status = "arrived"
            break
        if scen.get("expect_stop") and stop["t_stop"] is not None and S.t - event_t > stop["t_stop"] + 3:
            status = "stopped_as_expected"
            break
        S.t += dt
        k += 1

    if vid is not None:
        vid.release()
    peds.detach()
    hw_status = S.hw.status()
    S.hw.close()
    L = {kk: np.asarray(vv) for kk, vv in log.items()}
    ok_mask = L["health"] == "OK"
    moving_auto = (L["master"] == dbw.ACTIVE) & (L["v"] > 0.2)
    res = {
        "env": env_name, "scenario": scen_name, "seed": seed, "status": status,
        "sidewalk_type": env.engine.global_config["sidewalk_type"], "gnss": S.gnss.name,
        "route_m": round(route_len, 1),
        "completion": round(float(scorer.p[scorer.idx, 4] / scorer.p[-1, 4]), 3), "driver": args.driver,
        "sim_s": round(S.t, 1), "wall_s": round(time.time() - wall0, 1),
        "mean_mph": round(float(L["v"][moving_auto].mean()) * 2.237, 2) if moving_auto.any() else 0.0,
        "xte_max_m": round(float(L["xte"].max()), 3), "off_path_frac": round(1 - float(L["legal"].mean()), 4),
        "min_clear_static_m": round(float(L["clear_static"].min()), 2),
        "min_clear_ped_m": round(float(L["clear_ped"].min()), 2),
        "ped_collisions": collisions_ped, "ped_contacts_not_at_fault": contacts,
        "loc_err_ok_mean_m": round(float(L["loc_err"][ok_mask].mean()), 3) if ok_mask.any() else None,
        "loc_err_ok_max_m": round(float(L["loc_err"][ok_mask].max()), 3) if ok_mask.any() else None,
        "loc_err_moving_max_m": round(float(L["loc_err"][moving_auto].max()), 3) if moving_auto.any() else None,
        "health_frac": {h: round(float((L["health"] == h).mean()), 3) for h in ("OK", "DEGRADED", "LOST")},
        "steer_track_rms_deg": round(float(np.degrees(np.sqrt(np.mean(L["steer_err"][moving_auto] ** 2)))), 2)
        if moving_auto.any() else None,
        "final_firmware_state": hw_status["master"], "faults": hw_status["faults"],
        "kartech_ignored_frames": hw_status["kartech_ignored"], "j1939_tx_violations": hw_status["j1939_tx_violations"],
        "throttle_plausibility_fault": hw_status["throttle_fault"],
        "events": S.sup.events[-8:], "nav": S.nav.status,
    }
    if event_t is not None:
        res["event_t"] = event_t
        res["v_at_event_mps"] = round(stop["v_at_event"] or 0.0, 2)
        res["stop_time_s"] = round(stop["t_stop"], 2) if stop["t_stop"] is not None else None
        res["stop_dist_m"] = round(stop["dist"], 2)
    (out_dir / "result.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(out_dir / "log.npz", **{kk: (vv if vv.dtype != object else vv.astype(str))
                                                for kk, vv in L.items()})
    return res


def main():
    args = parse()
    if args.one_camera:
        from gem_drive.camera import CameraCalib
        from . import camrig
        camrig.PHYS = (CameraCalib.pinhole(1920, 1080, 73.0) if args.one_camera == "pinhole73"
                       else CameraCalib.load(args.one_camera))
    if args.list:
        print("ENVIRONMENTS"); [print(f"  {k:16s} {v['about']}") for k, v in ENVIRONMENTS.items()]
        print("SCENARIOS"); [print(f"  {k:16s} {v['about']}") for k, v in SCENARIOS.items()]
        return
    if args.suite:
        plan = [(e, s) for e in ("campus_core", "narrow_trees", "commercial_busy", "residential", "roundabout",
                                 "t_junction", "long_route") for s in ("nominal",)]
        plan += [("campus_core", s) for s in SCENARIOS if s != "nominal"]
        plan += [(e, "nominal") for e in ("gps_outage", "no_ntrip", "no_rtk")]
    else:
        plan = [(args.env, args.scenario)] * args.episodes

    operator = None
    if args.live:
        if not args.keyboard:
            try:
                operator = GamepadOperator()
                print("operator: gamepad", operator.name)
            except Exception as e:
                print(f"no gamepad ({e}); using keyboard")
        if operator is None:
            operator = KeyboardOperator()
            print("keys: A arm, E engage, SPACE deadman, ESC soft e-stop, K wireless e-stop, D disengage, "
                  "C clear, arrows teleop, X zero sticks, Q quit")

    if args.driver == "model" and args.weights is None:
        cands = sorted((ROOT / "models").glob("sidewalk_*.pt"), key=lambda p: p.stat().st_mtime)
        args.weights = str(cands[-1]) if cands else None
        print("sidewalk model:", args.weights or "NONE TRAINED YET -> stock comma weights (road-trained)")
    run_dir = ROOT / "out" / "system" / time.strftime("%Y%m%d-%H%M%S")
    results, envs = [], {}
    used = {}
    try:
        for i, (e, s) in enumerate(plan):
            ecfg = ENVIRONMENTS[e]
            key = (str(ecfg["map"]), ecfg["objects"])
            if key not in envs:
                for o in envs.values():
                    o.close()
                envs = {key: make_env(ecfg, 5000, args.camera or args.driver == "model")}
            env = envs[key]
            seeds = seeds_for(e, 40, args.seed + used.get(e, 0))
            res = None
            for sd in seeds:
                used[e] = sd - args.seed + 1
                res = run_episode(env, sd, e, s, args, run_dir / f"{i:02d}_{e}_{s}_{sd}", operator)
                if res["status"] != "no_route":
                    break
            print(json.dumps({k: v for k, v in res.items() if k != "events"}), flush=True)
            results.append(res)
    finally:
        for o in envs.values():
            o.close()
        if args.live:
            cv2.destroyAllWindows()
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "results.json").write_text(json.dumps(results, indent=1))
    print("results:", run_dir / "results.json")


if __name__ == "__main__":
    main()
