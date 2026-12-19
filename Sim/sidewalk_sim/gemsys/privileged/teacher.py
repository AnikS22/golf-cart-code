"""Teacher: ground-truth expert -> comma-format training targets (PRIVILEGED, sim only).

For the cart's CURRENT state (on-policy, wherever the student put it), roll the
expert forward 10 s in a kinematic model. Moving pedestrians use constant
velocity, as the expert itself predicts them. Express the result the way comma's
model outputs it, in the calibrated device frame at the camera (x forward, y right,
z down):

  plan   (33, 15)  pos, vel, acc, euler (yaw = + right), euler rate at T_IDXS
  edges  (2, 33, 2) left/right edge of the cart-legal surface, (y, z) at X_IDXS
                   (comma's road_edges head, re-meant as sidewalk edges)
  lead   (6, 4)    nearest pedestrian in the cart's corridor: x, y, v, a at LEAD_T_IDXS
  lead_prob (3,)   someone in the corridor now / within 2 s / within 4 s

This is DAgger's corrective label: what the expert would do from HERE. It is not a
replay of what the cart did (comma: pure behaviour cloning fails closed-loop).
"""
import copy
import math

import numpy as np

from gemsw.cart import GEM
from gemsw.controller import ExpertDriver
from ..camrig import CAM_HEIGHT
from ..policy import LEAD_T_IDXS, T_IDXS, X_IDXS

DT = 0.1
STEER_RATE = math.radians(540 / 16)          # EPAS column slew, road-wheel rad/s
EDGE_MAX_X = 35.0                            # label edges this far (beyond = masked)
EDGE_MAX_Y = 8.0


class Teacher:
    def __init__(self, cmap, path):
        self.cmap = cmap
        self.drv = ExpertDriver(path, steer_rate_max=STEER_RATE)
        self.reason = ""

    # ---------------------------------------------------------- rollout
    def rollout(self, pos, yaw, v, delta, peds):
        """pos = vehicle centre. Returns arrays over t = 0..10 s step DT of camera (x, y, yaw, v)."""
        hwb = GEM.wheelbase / 2
        self.drv._nearest(np.array([pos[0] - hwb * math.cos(yaw), pos[1] - hwb * math.sin(yaw)]))
        d = copy.copy(self.drv)                       # shallow: shares the path, own idx / integrator
        n = int(round(T_IDXS[-1] / DT)) + 1
        out = np.zeros((n, 4))
        x, y, th = float(pos[0]), float(pos[1]), float(yaw)
        rx, ry = x - hwb * math.cos(th), y - hwb * math.sin(th)
        peds = [(np.asarray(p), np.asarray(vel), r) for p, vel, r in peds]
        for k in range(n):
            cx, cy = rx + hwb * math.cos(th), ry + hwb * math.sin(th)
            out[k] = (cx + GEM.cam_x * math.cos(th), cy + GEM.cam_x * math.sin(th), th, v)
            t = k * DT
            moved = [(p + vel * t, vel, r) for p, vel, r in peds]
            steer, _, v_tgt = d.act((cx, cy), th, v, moved)
            if k == 0:
                self.reason = d.reason
            want = steer * math.radians(GEM.max_steer_deg)
            delta += float(np.clip(want - delta, -STEER_RATE * DT, STEER_RATE * DT))
            a = float(np.clip((v_tgt - v) / 0.5, -2.0, 1.2))
            v = max(0.0, v + a * DT)
            rx += v * math.cos(th) * DT
            ry += v * math.sin(th) * DT
            th += v * math.tan(delta) / GEM.wheelbase * DT
        return out

    # ---------------------------------------------------------- labels
    def labels(self, pos, yaw, v, delta, peds):
        traj = self.rollout(pos, yaw, v, delta, peds)
        cam0 = traj[0, :2]
        c, s = math.cos(yaw), math.sin(yaw)

        def to_calib(xy):                               # world -> (x fwd, y RIGHT)
            d = np.asarray(xy) - cam0
            return np.stack([c * d[..., 0] + s * d[..., 1], -(-s * d[..., 0] + c * d[..., 1])], -1)

        t = np.arange(len(traj)) * DT
        xs = np.interp(T_IDXS, t, traj[:, 0])
        ys = np.interp(T_IDXS, t, traj[:, 1])
        th = np.interp(T_IDXS, t, np.unwrap(traj[:, 2]))
        vv = np.interp(T_IDXS, t, traj[:, 3])
        p = to_calib(np.stack([xs, ys], -1))
        rel = th - yaw
        plan = np.zeros((33, 15), np.float32)
        plan[:, 0:2] = p
        plan[:, 3] = vv * np.cos(rel)                    # velocity in the current frame
        plan[:, 4] = -vv * np.sin(rel)
        acc = np.gradient(vv, T_IDXS)
        plan[:, 6] = acc * np.cos(rel)
        plan[:, 7] = -acc * np.sin(rel)
        plan[:, 11] = -rel                               # yaw, + = right (verified on stock comma)
        plan[:, 14] = -np.gradient(th, T_IDXS)

        # edges are defined on lines of constant x (comma's road_edges): only meaningful while
        # the path still runs roughly forward, so stop them where it has turned > 25 deg
        turned = np.nonzero(np.abs(rel) > math.radians(25))[0]
        x_lim = float(p[turned[0], 0]) if len(turned) else EDGE_MAX_X
        edges, edge_mask = self._edges(cam0, yaw, p, min(EDGE_MAX_X, x_lim))
        lead, lead_prob = self._lead(cam0, yaw, traj, peds, to_calib)
        return dict(plan=plan, edges=edges, edge_mask=edge_mask, lead=lead, lead_prob=lead_prob,
                    reason=self.reason)

    def _edges(self, cam0, yaw, p, x_max):
        """Lateral distance from the planned path to the edge of the cart-legal surface
        on lines of constant x (calib frame), at X_IDXS."""
        cm = self.cmap
        c, s = math.cos(yaw), math.sin(yaw)
        fwd, right = np.array([c, s]), np.array([s, -c])
        edges = np.zeros((2, 33, 2), np.float32)
        mask = np.zeros((2, 33), bool)
        ys = np.arange(0, EDGE_MAX_Y, cm.res)
        for i, X in enumerate(X_IDXS):
            if X > x_max or X > p[-1, 0] + 2:
                break
            y0 = float(np.interp(X, p[:, 0], p[:, 1])) if p[-1, 0] > p[0, 0] + 0.5 else 0.0
            for side, sign in ((0, -1), (1, +1)):
                pts = cam0[None] + X * fwd[None] + (y0 + sign * ys)[:, None] * right[None]
                g = cm.w2g(pts).astype(int)
                inb = (g[:, 0] >= 0) & (g[:, 1] >= 0) & (g[:, 0] < cm.W) & (g[:, 1] < cm.H)
                legal = np.zeros(len(ys), bool)
                legal[inb] = cm.legal[g[inb, 1], g[inb, 0]]
                if not legal[0]:
                    continue
                off = np.nonzero(~legal)[0]
                if len(off) == 0:
                    continue                            # edge beyond EDGE_MAX_Y: unknown
                edges[side, i] = (y0 + sign * ys[off[0]], CAM_HEIGHT)
                mask[side, i] = True
        return edges, mask

    def _lead(self, cam0, yaw, traj, peds, to_calib):
        """Closest pedestrian whose (constant-velocity) track enters the cart's swept corridor."""
        half = GEM.width / 2 + 0.5
        best = None
        corridor = traj[::5, :2]                         # every 0.5 s of the planned trajectory
        for xy, vel, r in peds:
            xy, vel = np.asarray(xy, float), np.asarray(vel, float)
            hits = []
            for k, tt in enumerate((0.0, 2.0, 4.0)):
                pp = xy + vel * tt
                if np.min(np.linalg.norm(corridor - pp[None], axis=1)) < half + r:
                    hits.append(k)
            if not hits:
                continue
            x_now = float(to_calib(xy)[0])
            if x_now < 0:
                continue
            if best is None or x_now < best[0]:
                best = (x_now, xy, vel, hits)
        lead = np.zeros((6, 4), np.float32)
        prob = np.zeros(3, np.float32)
        if best is not None:
            _, xy, vel, hits = best
            c, s = math.cos(yaw), math.sin(yaw)
            v_long = float(vel[0] * c + vel[1] * s)
            for k, tt in enumerate(LEAD_T_IDXS):
                lead[k, :2] = to_calib(xy + vel * tt)
                lead[k, 2] = v_long
            prob[hits] = 1.0
        return lead, prob
