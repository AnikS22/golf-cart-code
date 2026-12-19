#!/usr/bin/env python3
"""Sidewalk fine-tuning data: comma-format frames + teacher labels, on-policy.

  # round 0: the teacher drives with injected steering noise (DART), so the data
  #          contains recoveries, not only perfect driving
  .venv/bin/python -m gemsys.datagen --episodes 40 --driver teacher --out data/gemsys/r0

  # round k (DAgger): the fine-tuned model drives; the teacher only LABELS each state,
  #          and takes over when the student leaves the path / gets too close
  .venv/bin/python -m gemsys.datagen --episodes 40 --driver student \\
        --weights models/sidewalk_r1.pt --out data/gemsys/r1

Writes per episode: narrow.npy / wide.npy (N, 6, 128, 256) uint8 YUV at 5 Hz, and
labels.npz (plan, edges, edge_mask, lead, lead_prob, desire, v_ego, steer, teacher_on,
pose). Ground truth appears ONLY in labels.npz (training targets) and pose (debug).
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from gemsw.cart import GEM, register_gem_ego
from gemsw.cart_map import CartMap
from gemsw.peds import PedestrianSim
from gemsw.run import plan_route

from . import camrig
from .environments import ENVIRONMENTS, seeds_for
from .nav import desire_from_route
from .policy import DESIRE
from .privileged.teacher import Teacher

HZ = 25.0
FS = 5                         # 25 Hz / 5 = 5 Hz context (comma: 20 Hz / 4)
MAX_STEER = math.radians(GEM.max_steer_deg)
STEER_RATE = math.radians(540 / 16)


def make_env(map_, objects, n_seeds):
    register_gem_ego()
    from metaurban import SidewalkStaticMetaUrbanEnv
    from metaurban.obs.state_obs import LidarStateObservation
    from gemsw.base_config import base_config
    cfg = base_config(seed_count=n_seeds)
    cfg.update(map=int(map_) if str(map_).isdigit() else map_, start_seed=0, object_density=objects,
               use_render=False, norm_pixel=False, image_observation=True,
               agent_observation=LidarStateObservation, window_size=(64, 64),
               sensors=camrig.sensors_cfg(), horizon=100000, decision_repeat=2)
    cfg["vehicle_config"].update(image_source="wide", max_steering=GEM.max_steer_deg,
                                 max_speed_km_h=GEM.vmax_lsv * 3.6, max_engine_force=GEM.sim_engine_force,
                                 max_brake_force=GEM.sim_brake_force)
    return SidewalkStaticMetaUrbanEnv(cfg)


class Column:
    """Steering column stand-in for data runs (rate limit + lag of the EPAS model)."""

    def __init__(self):
        self.delta = 0.0

    def step(self, cmd, dt):
        tgt = float(np.clip(cmd, -MAX_STEER, MAX_STEER))
        d = np.clip(tgt - self.delta, -STEER_RATE * dt, STEER_RATE * dt)
        self.delta += float(d) * min(1.0, dt / 0.06 + 0.5)
        return self.delta


def run_episode(env, env_name, seed, driver, student, out_dir, rng, max_s=None):
    ecfg = ENVIRONMENTS[env_name]
    env.reset(seed=seed)
    statics = list(env.engine.managers["asset_manager"].spawned_objects.values())
    cmap = CartMap(env.engine.current_map, statics, physics_world=env.engine.physics_world)
    r = plan_route(cmap, rng, ecfg["min_route"])
    if r is None:
        return None
    start, goal, path = r
    agent = env.agent
    hwb = GEM.wheelbase / 2
    agent.set_position((start[0] + hwb * math.cos(start[2]), start[1] + hwb * math.sin(start[2])))
    agent.set_heading_theta(start[2])
    agent.set_velocity([0, 0], 0)
    camrig.mount(env)
    teacher = Teacher(cmap, path)
    peds = PedestrianSim(cmap, rng, route=path, n_wander=ecfg["wanderers"], n_cross=ecfg["crossers"])
    peds.attach(env.engine)
    route_xy = path[::20, :2]                       # what the GPS mission carries (every 5 m)
    if student is not None:
        student.reset()
    col = Column()
    dt = 1.0 / HZ
    ierr, ou, pulse_t, pulse, pulse_end = 0.0, 0.0, 2.0, 0.0, 0.0
    teacher_hold = 0.0
    rec = {k: [] for k in ("plan", "edges", "edge_mask", "lead", "lead_prob", "desire", "v_ego", "steer",
                           "teacher_on", "pose")}
    narrow, wide = [], []
    stats = dict(interventions=0, student_s=0.0, dist=0.0)
    max_s = max_s or path[-1, 4] / 0.7 + 30
    t, k, v, stuck_t = 0.0, 0, 0.0, 0.0
    status = "timeout"
    lab = None
    while t < max_s:
        pos = np.array(agent.position)
        yaw = float(agent.heading_theta)
        v = float(np.linalg.norm(agent.velocity))
        obs_peds = peds.observations()
        tick = k % FS == 0                               # 5 Hz: frames, labels, student
        if tick:
            yn = camrig.bgr_to_yuv6(camrig.grab_rgb(env, "narrow"))
            yw = camrig.bgr_to_yuv6(camrig.grab_rgb(env, "wide"))
            desire = desire_from_route(route_xy, pos, yaw)

        if k % FS == 0 or lab is None:
            lab = teacher.labels(pos, yaw, v, col.delta, obs_peds)
        rear = pos - hwb * np.array([math.cos(yaw), math.sin(yaw)])
        xte = teacher.drv.cross_track(rear)
        t_steer, _, t_v = teacher.drv.act(pos, yaw, v, obs_peds)

        # ---- who drives
        use_teacher = driver == "teacher"
        if student is not None:
            if tick:
                out = student.step(yn, yw, v, desire)
                s_delta = -math.atan(out.curvature * GEM.wheelbase)      # comma curvature + = right
                s_v = max(0.0, min(GEM.vmax_phase1, out.v_target))
            # safety net: the teacher takes over when the student goes wrong (counted)
            clear_ped = min([np.linalg.norm(np.asarray(p) - pos) - rr for p, _, rr in obs_peds] + [99])
            if teacher_hold <= 0 and (xte > 1.0 or not cmap.footprint_legal(pos[0], pos[1], yaw)
                                      or clear_ped < 1.6):
                teacher_hold = 2.0
                stats["interventions"] += 1
            if teacher_hold > 0:
                teacher_hold -= dt
                use_teacher = True
                if teacher_hold <= 0 and xte > 0.3:
                    teacher_hold = 0.5
            else:
                stats["student_s"] += dt
        if use_teacher:
            cmd_delta, v_tgt = t_steer * MAX_STEER, t_v
            if driver == "teacher":                          # DART: perturb what is executed
                ou += -ou * dt / 1.5 + rng.normal(0, 0.9) * math.sqrt(dt) * math.radians(3)
                k_path = abs(float(teacher.drv.p[teacher.drv.idx, 3]))
                if t > pulse_t and k_path < 0.08:            # a 0.6 s steering kick every 3-7 s, not mid-turn
                    pulse_t = t + rng.uniform(3, 7)
                    pulse_end = t + 0.6
                    pulse = math.radians(rng.choice([-1, 1]) * rng.uniform(4, 10))
                cmd_delta += ou + (pulse if t < pulse_end else 0.0)
        else:
            cmd_delta, v_tgt = s_delta, s_v

        if tick:
            narrow.append(yn); wide.append(yw)
            for key in ("plan", "edges", "edge_mask", "lead", "lead_prob"):
                rec[key].append(lab[key])
            rec["desire"].append(DESIRE[desire]); rec["v_ego"].append(v); rec["steer"].append(col.delta)
            rec["teacher_on"].append(use_teacher); rec["pose"].append((pos[0], pos[1], yaw))

        # steering-lag gate (as run_system): slow down while the column catches up
        lag = abs(cmd_delta - col.delta)
        v_tgt *= float(np.clip(1.0 - (lag - math.radians(4)) / math.radians(12), 0.15, 1.0))
        delta = col.step(cmd_delta, dt)
        err = v_tgt - v
        ierr = float(np.clip(ierr + err * dt, -1, 1))
        u = float(np.clip(0.6 * err + 0.3 * ierr, -1, 1))
        if v_tgt < 0.05 and v < 0.3:
            u = -1.0
        env.step([float(np.clip(delta / MAX_STEER, -1, 1)), u])
        s_now = float(teacher.drv.p[teacher.drv.idx, 4])
        peds.step(dt, s_now, pos)
        peds.sync()
        stats["dist"] += v * dt
        t += dt
        k += 1
        if teacher.drv.remaining < 1.0 and v < 0.2:
            status = "arrived"
            break
        # stuck (e.g. on a curb): not waiting for a person, yet not moving for 6 s
        stuck_t = stuck_t + dt if (v < 0.1 and v_tgt > 0.3) else 0.0
        if stuck_t > 6.0:
            status = "stuck"
            n_drop = int(stuck_t * HZ / FS)          # don't train on frames of being wedged
            narrow, wide = narrow[:-n_drop], wide[:-n_drop]
            rec = {k_: v_[:-n_drop] for k_, v_ in rec.items()}
            break
    peds.detach()
    out_dir.mkdir(parents=True, exist_ok=True)
    np.save(out_dir / "narrow.npy", np.stack(narrow))
    np.save(out_dir / "wide.npy", np.stack(wide))
    np.savez_compressed(out_dir / "labels.npz", **{k_: np.asarray(v_) for k_, v_ in rec.items()})
    meta = dict(env=env_name, seed=seed, driver=driver, status=status, frames=len(narrow),
                route_m=float(path[-1, 4]), sim_s=round(t, 1), **{k_: round(v_, 2) for k_, v_ in stats.items()})
    (out_dir / "meta.json").write_text(json.dumps(meta))
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=20)
    ap.add_argument("--envs", default="campus_core,narrow_trees,commercial_busy,residential,t_junction,roundabout")
    ap.add_argument("--driver", choices=["teacher", "student"], default="teacher")
    ap.add_argument("--weights", default=None, help="student weights (.pt); default = stock comma")
    ap.add_argument("--out", default="data/gemsys/r0")
    ap.add_argument("--seed-offset", type=int, default=0)
    args = ap.parse_args()
    envs = args.envs.split(",")
    student = None
    if args.driver == "student":
        from .policy import CommaPolicy
        student = CommaPolicy(args.weights, frame_skip=1, hz=HZ / FS)    # 5 Hz, same 0.2 s pairs
    out = Path(args.out)
    by_map = {}
    for i in range(args.episodes):
        name = envs[i % len(envs)]
        by_map.setdefault(ENVIRONMENTS[name]["map"], []).append((i, name))
    for map_, items in by_map.items():
        ecfg = ENVIRONMENTS[items[0][1]]
        env = make_env(map_, ecfg["objects"], 20000)
        try:
            for i, name in items:
                seed = seeds_for(name, 1, start=1000 + 37 * i + args.seed_offset)[0]
                rng = np.random.default_rng(seed + 7)
                t0 = time.time()
                m = run_episode(env, name, seed, args.driver, student, out / f"ep{i:04d}_{name}_{seed}", rng)
                if m:
                    m["wall_s"] = round(time.time() - t0, 1)
                    print(json.dumps(m), flush=True)
        finally:
            env.close()


if __name__ == "__main__":
    main()
