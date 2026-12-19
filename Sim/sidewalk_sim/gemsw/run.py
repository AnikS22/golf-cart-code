#!/usr/bin/env python3
"""Drive the GEM E4 along cart-legal campus paths in MetaUrban.

Each episode:
  1. MetaUrban procedurally generates a block of sidewalks / crosswalks / street furniture.
  2. CartMap keeps only surface a golf cart may use (clear sidewalk zone + crosswalks,
     wide enough for the cart), minus every static object.
  3. Hybrid A* plans a route between two random poses that the real GEM can follow
     (wheelbase 1.83 m, ±28° steer, 3-circle footprint + 0.3 m margin).
  4. The ExpertDriver drives it with Bullet vehicle physics: pure pursuit, curvature
     speed limits, and yields to pedestrians (wanderers + dart-out crossers).
  5. We score it (route completion, off-path, collisions, clearance) and optionally
     record the narrow (Leopard 60°) + wide (ZED 2i 110°) dashcams with comma-style
     future-trajectory labels for model training.

Usage:
  .venv/bin/python -m gemsw.run --episodes 3 --video            # watch it (out/*.mp4)
  .venv/bin/python -m gemsw.run --episodes 50 --save-data       # make a dataset (data/)
  .venv/bin/python -m gemsw.run --episodes 20 --map 4           # random 4-block maps
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from .base_config import base_config
from .cart import GEM, register_gem_ego
from .cart_map import CartMap, HybridAStar, densify
from .controller import ExpertDriver
from .peds import PedestrianSim

ROOT = Path(__file__).resolve().parent.parent
T_IDXS = np.array([10.0 * (i / 32) ** 2 for i in range(33)])  # openpilot's plan time grid
IMG_W, IMG_H = 512, 256                                        # openpilot model frame size


def parse():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--map", default="X", help="MetaUrban block string (X, S, C, T, O, XSC...) or int block count")
    ap.add_argument("--vmax", type=float, default=GEM.vmax_phase1, help="m/s (default 5 mph Phase-1 governor)")
    ap.add_argument("--min-route", type=float, default=50.0, help="m")
    ap.add_argument("--wanderers", type=int, default=12)
    ap.add_argument("--crossers", type=int, default=4)
    ap.add_argument("--object-density", type=float, default=0.6)
    ap.add_argument("--video", action="store_true", help="write out/ep_XXX.mp4 (dashcam + top-down)")
    ap.add_argument("--save-data", action="store_true", help="write data/ep_XXX/ (narrow.mp4, wide.mp4, labels.npz)")
    ap.add_argument("--window", action="store_true", help="live Panda3D window (chase cam)")
    ap.add_argument("--max-tex", type=int, default=0, help="optional texture cap (px), 0 = off")
    return ap.parse_args()


def make_env(args):
    register_gem_ego()
    if args.max_tex:   # optional texture cap; NOTE breaks MetaUrban's heightfield below ~4096
        from panda3d.core import loadPrcFileData
        loadPrcFileData("", f"max-texture-dimension {args.max_tex}")
    from metaurban import SidewalkStaticMetaUrbanEnv
    from metaurban.component.sensors.rgb_camera import RGBCamera
    from metaurban.obs.state_obs import LidarStateObservation
    m = args.map
    cfg = base_config(seed_count=max(args.episodes, 1) + 1000)
    cfg.update(
        map=int(m) if str(m).isdigit() else m,
        start_seed=args.seed,
        object_density=args.object_density,
        use_render=args.window,
        norm_pixel=False,
        image_observation=bool(args.video or args.save_data),   # cameras exist only if this is on
        agent_observation=LidarStateObservation,  # ...but don't render one every step: we grab() ourselves
        window_size=(64, 64),                     # hidden main window; was 1200x900 and rendered every frame
        sensors=dict(narrow=(RGBCamera, IMG_W, IMG_H), wide=(RGBCamera, IMG_W, IMG_H)),
        horizon=100000,
    )
    cfg["vehicle_config"].update(image_source="wide", max_steering=GEM.max_steer_deg, max_speed_km_h=GEM.vmax_lsv * 3.6,
                                 max_engine_force=GEM.sim_engine_force, max_brake_force=GEM.sim_brake_force)
    return SidewalkStaticMetaUrbanEnv(cfg)


def mount_cameras(env):
    """Attach narrow + wide cameras to the cart at the windshield mount once per episode
    (cart_parameters.xacro: x=+0.45 m, z=1.50 m from base_link = vehicle centre).
    Panda3D vehicle frame: +y forward, +z up. Mounting once means each env.step renders
    them a single time; re-mounting per frame (perceive(new_parent)) costs 2 extra renders."""
    for name, fov in (("narrow", GEM.narrow_fov_deg), ("wide", GEM.wide_fov_deg)):
        if name not in env.engine.sensors:
            continue
        cam = env.engine.get_sensor(name)
        cam.get_lens().setFov(fov, fov * IMG_H / IMG_W)
        # origin = chassis centre, 0.42 m above the ground (gemsys/camrig.py); cam_z is above GROUND
        cam.track(env.agent.origin, [0.0, GEM.cam_x, GEM.cam_z - 0.42], [0, 0, 0])


def grab(env, name):
    """Last rendered frame of a mounted camera (no extra render), uint8 BGR."""
    img = env.engine.get_sensor(name).perceive(False)
    return np.ascontiguousarray(img[..., :3].astype(np.uint8))


class TopDown:
    """Static map raster + per-frame overlay, centred on the cart."""

    def __init__(self, cmap, path, px_per_m=8, view_m=40):
        self.m, self.k, self.view = cmap, px_per_m, view_m
        f = int(round(1 / (cmap.res * px_per_m))) or 1
        base = np.full(cmap.legal[::f, ::f].shape + (3,), 40, np.uint8)
        base[cmap.legal[::f, ::f]] = (170, 170, 170)
        base[cmap.too_narrow[::f, ::f]] = (60, 170, 200)
        self.f, self.base = f, base
        for pos, L, W, hd in cmap.objects:
            box = cv2.boxPoints(((float(pos[0]), float(pos[1])), (L, W), math.degrees(hd)))
            cv2.fillPoly(self.base, [self._px(box).astype(np.int32)], (40, 40, 200))
        cv2.polylines(self.base, [self._px(path[:, :2]).astype(np.int32)], False, (220, 120, 30), 2)

    def _px(self, xy):
        return self.m.w2g(xy) / self.f

    def draw(self, pos, th, peds, reason):
        img = self.base.copy()
        hl, hw = GEM.length / 2, GEM.width / 2
        c, s = math.cos(th), math.sin(th)
        rect = np.array([[pos[0] + a * c - b * s, pos[1] + a * s + b * c]
                         for a, b in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]])
        cv2.fillPoly(img, [self._px(rect).astype(np.int32)], (0, 200, 0))
        for xy, vel, r in peds:
            p = self._px(xy).astype(int)
            cv2.circle(img, tuple(p), max(2, int(r * self.k)), (0, 220, 255), -1)
        cx, cy = self._px(pos).astype(int)
        h = int(self.view * self.k / 2)
        pad = cv2.copyMakeBorder(img, h, h, h, h, cv2.BORDER_CONSTANT, value=(20, 20, 20))
        crop = pad[cy:cy + 2 * h, cx:cx + 2 * h]
        crop = cv2.flip(crop, 0)  # world y up
        crop = cv2.resize(crop, (IMG_H, IMG_H))
        cv2.putText(crop, reason, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        return crop


def plan_route(cmap, rng, min_route):
    planner = HybridAStar(cmap)
    for _ in range(25):
        start = cmap.sample_pose(rng)
        goal = cmap.sample_pose(rng)
        if math.hypot(goal[0] - start[0], goal[1] - start[1]) < min_route * 0.6:
            continue
        raw = planner.plan(start, goal, max_iter=60000)
        if raw is None or len(raw) < 4:
            continue
        path = densify(raw)
        if path[-1, 4] >= min_route:
            return start, goal, path
    return None


def future_labels(poses, speeds, hz):
    """openpilot-style plan target: the cart's *actual* future positions at T_IDXS,
    expressed in the cart's frame at time t (x fwd, y left). NaN past episode end."""
    n = len(poses)
    t = np.arange(n) / hz
    out = np.full((n, len(T_IDXS), 3), np.nan, np.float32)  # x, y, heading
    for i in range(n):
        tt = t[i] + T_IDXS
        ok = tt <= t[-1]
        x = np.interp(tt[ok], t, poses[:, 0]) - poses[i, 0]
        y = np.interp(tt[ok], t, poses[:, 1]) - poses[i, 1]
        th = np.interp(tt[ok], t, np.unwrap(poses[:, 2])) - poses[i, 2]
        c, s = math.cos(poses[i, 2]), math.sin(poses[i, 2])
        out[i, ok, 0] = c * x + s * y
        out[i, ok, 1] = -s * x + c * y
        out[i, ok, 2] = th
    return out


def run_episode(env, args, ep, rng):
    env.reset(seed=args.seed + ep)
    agent = env.agent
    statics = list(env.engine.managers["asset_manager"].spawned_objects.values())
    cmap = CartMap(env.engine.current_map, statics, physics_world=env.engine.physics_world)
    r = plan_route(cmap, rng, args.min_route)
    if r is None:
        return {"episode": ep, "status": "no_route"}
    start, goal, path = r
    hw = GEM.wheelbase / 2   # planner poses are rear-axle; MetaUrban positions are vehicle centre
    agent.set_position((start[0] + hw * math.cos(start[2]), start[1] + hw * math.sin(start[2])))
    agent.set_heading_theta(start[2])
    agent.set_velocity([0, 0], 0)

    if args.video or args.save_data:
        mount_cameras(env)
    peds = PedestrianSim(cmap, rng, route=path, n_wander=args.wanderers, n_cross=args.crossers)
    peds.attach(env.engine)
    drv = ExpertDriver(path, vmax=args.vmax)
    td = TopDown(cmap, path)

    dt = env.config["physics_world_step_size"] * env.config["decision_repeat"]
    hz = 1.0 / dt
    max_steps = int((path[-1, 4] / max(args.vmax * 0.4, 0.3) + 60) * hz)

    vid = None
    if args.video:
        (ROOT / "out").mkdir(exist_ok=True)
        vid = cv2.VideoWriter(str(ROOT / "out" / f"ep_{ep:03d}.mp4"), cv2.VideoWriter_fourcc(*"avc1"),
                              int(hz), (IMG_W + IMG_H, IMG_H))
    dvid = None
    if args.save_data:
        ddir = ROOT / "data" / f"ep_{args.seed + ep:05d}"
        ddir.mkdir(parents=True, exist_ok=True)
        dvid = {n: cv2.VideoWriter(str(ddir / f"{n}.mp4"), cv2.VideoWriter_fourcc(*"avc1"), int(hz), (IMG_W, IMG_H))
                for n in ("narrow", "wide")}

    log = dict(pose=[], speed=[], steer=[], accel=[], v_tgt=[], xte=[], legal=[], clear_static=[],
               clear_ped=[], yield_=[])
    collisions_ped, contacts_not_at_fault, status = 0, 0, "timeout"
    in_contact = set()
    for k in range(max_steps):
        pos = np.array(agent.position, float)
        th = float(agent.heading_theta)
        v = float(agent.speed)
        obs_peds = peds.observations()
        steer, acc, v_tgt = drv.act(pos, th, v, obs_peds)
        _, _, tm, tc, info = env.step([steer, acc])
        peds.step(dt, float(drv.p[drv.idx, 4]))
        peds.sync()

        # --- metrics ---
        c, s = math.cos(th), math.sin(th)
        cs = min(cmap.clearance_at((pos[0] + o * c, pos[1] + o * s)) for o in cmap.circle_offs) - cmap.circle_r
        cp = 99.0
        for j, (xy, vel, rad) in enumerate(obs_peds):
            d = np.asarray(xy) - pos
            lx, ly = c * d[0] + s * d[1], -s * d[0] + c * d[1]
            dx = max(abs(lx) - GEM.length / 2, 0)
            dy = max(abs(ly) - GEM.width / 2, 0)
            dist = math.hypot(dx, dy) - rad
            cp = min(cp, dist)
            if dist <= 0 and j not in in_contact:
                # at fault = cart moving and the person is ahead of its centre.
                # (Stand-in pedestrians never yield, so they can walk into a stopped cart.)
                if v > 0.3 and lx > 0:
                    collisions_ped += 1
                else:
                    contacts_not_at_fault += 1
                in_contact.add(j)
            elif dist > 0.3:
                in_contact.discard(j)
        log["pose"].append((pos[0], pos[1], th))
        log["speed"].append(v)
        log["steer"].append(steer)
        log["accel"].append(acc)
        log["v_tgt"].append(v_tgt)
        log["xte"].append(drv.cross_track(pos - GEM.wheelbase / 2 * np.array([c, s])))
        log["legal"].append(cmap.footprint_legal(pos[0], pos[1], th))
        log["clear_static"].append(cs)
        log["clear_ped"].append(cp)
        log["yield_"].append(drv.reason == "yield")

        if vid is not None or dvid is not None:
            wide = grab(env, "wide")
            if dvid is not None:
                narrow = grab(env, "narrow")
                dvid["narrow"].write(narrow)
                dvid["wide"].write(wide)
            if vid is not None:
                dash = wide.copy()
                cv2.putText(dash, f"{v * 2.237:4.1f} mph  tgt {v_tgt * 2.237:4.1f}  steer {steer:+.2f}",
                            (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                vid.write(np.hstack([dash, td.draw(pos, th, obs_peds, drv.reason)]))

        if info.get("crash_building") or info.get("crash_object"):
            status = "crash_static"
            break
        if drv.remaining < 1.0 and v < 0.3:
            status = "arrived"
            break

    if vid is not None:
        vid.release()
    peds.detach()
    L = {k: np.asarray(v) for k, v in log.items()}
    if dvid is not None:
        for w in dvid.values():
            w.release()
        np.savez_compressed(ddir / "labels.npz", hz=hz, pose=L["pose"], speed=L["speed"], steer=L["steer"],
                            accel=L["accel"], plan_target=future_labels(L["pose"], L["speed"], hz),
                            t_idxs=T_IDXS, route=path, fov_narrow=GEM.narrow_fov_deg, fov_wide=GEM.wide_fov_deg)
    done_m = float(drv.p[drv.idx, 4])
    return {
        "episode": ep, "seed": args.seed + ep, "status": status,
        "sidewalk_type": env.engine.global_config["sidewalk_type"],
        "route_m": round(float(path[-1, 4]), 1),
        "completion": round(done_m / float(path[-1, 4]), 3),
        "time_s": round(len(L["speed"]) / hz, 1),
        "mean_mph": round(float(L["speed"].mean()) * 2.237, 2),
        "max_mph": round(float(L["speed"].max()) * 2.237, 2),
        "xte_mean_m": round(float(L["xte"].mean()), 3),
        "xte_max_m": round(float(L["xte"].max()), 3),
        "off_path_frac": round(1 - float(L["legal"].mean()), 4),
        "min_clear_static_m": round(float(L["clear_static"].min()), 2),
        "min_clear_ped_m": round(float(L["clear_ped"].min()), 2),
        "ped_collisions": collisions_ped,
        "ped_contacts_cart_stopped_or_from_behind": contacts_not_at_fault,
        "yield_frac": round(float(L["yield_"].mean()), 3),
    }


def main():
    args = parse()
    rng = np.random.default_rng(args.seed)
    env = make_env(args)
    results = []
    try:
        for ep in range(args.episodes):
            t0 = time.time()
            r = run_episode(env, args, ep, rng)
            r["wall_s"] = round(time.time() - t0, 1)
            print(json.dumps(r), flush=True)
            results.append(r)
    finally:
        env.close()
    ok = [r for r in results if r["status"] != "no_route"]
    if ok:
        summ = {
            "episodes": len(ok),
            "arrived": sum(r["status"] == "arrived" for r in ok),
            "ped_collisions": sum(r["ped_collisions"] for r in ok),
            "static_crashes": sum(r["status"] == "crash_static" for r in ok),
            "mean_off_path_frac": round(float(np.mean([r["off_path_frac"] for r in ok])), 4),
            "worst_xte_m": max(r["xte_max_m"] for r in ok),
            "min_clear_ped_m": min(r["min_clear_ped_m"] for r in ok),
        }
        print("SUMMARY", json.dumps(summ))
        (ROOT / "out").mkdir(exist_ok=True)
        (ROOT / "out" / "results.json").write_text(json.dumps({"summary": summ, "episodes": results}, indent=1))


if __name__ == "__main__":
    main()
