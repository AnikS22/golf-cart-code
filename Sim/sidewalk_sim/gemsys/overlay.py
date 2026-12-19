"""Dashcam overlay: draw what the stack believes onto the front camera image.

  green tint   cart-legal surface wide enough for the cart (CartMap.usable)
  yellow tint  cart-legal but too narrow to plan on (CartMap.too_narrow)
  red tint     not legal for the cart (road, grass, ...) — within 25 m only
  orange band  the planned path (Hybrid A*), cart-width, with 5 m distance ticks
  white arc    where the CURRENT steering angle takes the cart in the next 3 s
  cyan boxes   pedestrians the planner is reacting to
  magenta line the goal / stop distance when the planner is braking

Projection uses the Panda3D camera's own world matrix and lens, so the overlay
stays registered as the camera moves. The ground is a plane at the height under
the cart (ray cast down, ignoring the cart itself). Sidewalks here are flat
within a few cm, so that is good to about a pixel at 10 m.
"""
import math

import cv2
import numpy as np
from panda3d.core import Point3

from gemsw.cart import GEM

FAR_M = 25.0


class DashOverlay:
    def __init__(self, env, cam_name="wide"):
        self.env = env
        self.cam = env.engine.get_sensor(cam_name)
        self.render = env.engine.render
        self.ground_z = None
        self._rays = None

    # ------------------------------------------------------------ geometry
    def _ground(self):
        a = self.env.agent
        x, y = a.position
        pw = self.env.engine.physics_world
        hits = []
        for world in (pw.static_world, pw.dynamic_world):
            res = world.rayTestAll(Point3(x, y, 6), Point3(x, y, -6))
            for i in range(res.getNumHits()):
                h = res.getHit(i)
                name = h.getNode().getName()
                if any(b in name.upper() for b in ("VEHICLE", "PEDESTRIAN", "DETECTOR", "MASK")):
                    continue
                hits.append(h.getHitPos()[2])
        if hits:
            z = max(hits)
            self.ground_z = z if self.ground_z is None else 0.7 * self.ground_z + 0.3 * z
        elif self.ground_z is None:
            self.ground_z = 0.0
        return self.ground_z

    def _mats(self):
        M = np.array(self.cam.cam.getMat(self.render), dtype=np.float64).reshape(4, 4)   # cam -> world (row vec)
        P = np.array(self.cam.get_lens().getProjectionMat(), dtype=np.float64).reshape(4, 4)
        return M, P

    def project(self, pts, H, W, M, P):
        """World points (N,3) -> pixels (N,2), mask of points in front of the camera."""
        pts = np.asarray(pts, np.float64)
        hom = np.c_[pts, np.ones(len(pts))]
        pc = hom @ np.linalg.inv(M)
        clip = pc @ P
        front = pc[:, 1] > 0.3          # Panda camera looks down +y
        w = np.where(np.abs(clip[:, 3]) < 1e-9, 1e-9, clip[:, 3])
        nx, ny = clip[:, 0] / w, clip[:, 1] / w
        uv = np.c_[(nx + 1) * 0.5 * W, (1 - ny) * 0.5 * H]
        return uv, front

    def _pixel_rays(self, H, W, P):
        """Camera-frame ray direction for every pixel (constant for a fixed lens)."""
        if self._rays is None or self._rays[0].shape != (H, W):
            Pinv = np.linalg.inv(P)
            v, u = np.mgrid[0:H, 0:W]
            nx = (u + 0.5) / W * 2 - 1
            ny = 1 - (v + 0.5) / H * 2
            far = np.stack([nx, ny, np.ones_like(nx), np.ones_like(nx)], -1) @ Pinv
            d = far[..., :3] / far[..., 3:4]
            self._rays = (d[..., 0], d[..., 1], d[..., 2])
        return self._rays

    # ------------------------------------------------------------ drawing
    def draw(self, img, cmap, path=None, path_idx=0, steer_road=0.0, peds=(), v_target=None):
        img = img.copy()
        H, W = img.shape[:2]
        M, P = self._mats()
        gz = self._ground()
        cam_pos = M[3, :3]

        # 1. surface classes by inverse perspective: every pixel ray -> ground plane -> map cell
        dx, dy, dz = self._pixel_rays(H, W, P)
        R = M[:3, :3]
        wx = dx * R[0, 0] + dy * R[1, 0] + dz * R[2, 0]
        wy = dx * R[0, 1] + dy * R[1, 1] + dz * R[2, 1]
        wz = dx * R[0, 2] + dy * R[1, 2] + dz * R[2, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (gz - cam_pos[2]) / wz
        ok = (wz < -1e-6) & (s > 0)
        gx, gy = cam_pos[0] + s * wx, cam_pos[1] + s * wy
        dist = np.hypot(gx - cam_pos[0], gy - cam_pos[1])
        ok &= dist < FAR_M
        ij = cmap.w2g(np.stack([gx[ok], gy[ok]], -1)).astype(np.int64)
        inb = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < cmap.legal.shape[1]) & (ij[:, 1] < cmap.legal.shape[0])
        cls = np.zeros(len(ij), np.uint8)           # 0 = not legal
        ii, jj = ij[inb, 1], ij[inb, 0]
        sub = np.zeros(inb.sum(), np.uint8)
        sub[cmap.legal[ii, jj]] = 2
        sub[cmap.too_narrow[ii, jj]] = 1
        sub[cmap.usable[ii, jj]] = 3
        cls[inb] = sub
        tint = np.zeros((H, W, 3), np.float32)
        alpha = np.zeros((H, W), np.float32)
        colors = {0: ((40, 40, 230), 0.22), 1: ((0, 220, 255), 0.35), 3: ((60, 220, 60), 0.30)}
        idx = np.flatnonzero(ok.ravel())
        for c, (bgr, a) in colors.items():
            sel = idx[cls == c]
            tint.reshape(-1, 3)[sel] = bgr
            alpha.reshape(-1)[sel] = a
        # fade with distance so the far field stays readable
        alpha *= np.clip(1.2 - dist / FAR_M, 0, 1).astype(np.float32)
        img = (img * (1 - alpha[..., None]) + tint * alpha[..., None]).astype(np.uint8)

        # 2. planned path: a cart-width band on the ground
        if path is not None and len(path) > 1:
            p = path[max(0, path_idx):]
            d0 = p[0, 4]
            p = p[p[:, 4] - d0 < FAR_M + 5]
            if len(p) > 1:
                hw = GEM.width / 2
                th = p[:, 2]
                nrm = np.c_[-np.sin(th), np.cos(th)]
                L = np.c_[p[:, :2] + hw * nrm, np.full(len(p), gz)]
                Rr = np.c_[p[:, :2] - hw * nrm, np.full(len(p), gz)]
                C = np.c_[p[:, :2], np.full(len(p), gz)]
                band = img.copy()
                for k in range(len(p) - 1):
                    quad = np.vstack([L[k:k + 2], Rr[k:k + 2][::-1]])
                    uv, fr = self.project(quad, H, W, M, P)
                    if fr.all():
                        cv2.fillPoly(band, [uv.astype(np.int32)], (0, 140, 255))
                img = cv2.addWeighted(band, 0.35, img, 0.65, 0)
                for edge in (L, Rr):
                    uv, fr = self.project(edge, H, W, M, P)
                    seg = uv[fr].astype(np.int32)
                    if len(seg) > 1:
                        cv2.polylines(img, [seg], False, (0, 160, 255), 2, cv2.LINE_AA)
                # 5 m ticks
                for m in range(5, int(FAR_M) + 1, 5):
                    k = np.searchsorted(p[:, 4] - d0, m)
                    if k < len(p):
                        uv, fr = self.project(np.vstack([L[k], Rr[k]]), H, W, M, P)
                        if fr.all():
                            a_, b_ = uv.astype(int)
                            cv2.line(img, tuple(a_), tuple(b_), (255, 255, 255), 1, cv2.LINE_AA)
                            cv2.putText(img, f"{m}m", (int(b_[0]) + 3, int(b_[1])), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.35, (255, 255, 255), 1, cv2.LINE_AA)
                # stop marker if the planner is braking to zero
                if v_target is not None and v_target < 0.05:
                    uv, fr = self.project(np.vstack([L[min(3, len(L) - 1)], Rr[min(3, len(L) - 1)]]), H, W, M, P)
                    if fr.all():
                        a_, b_ = uv.astype(int)
                        cv2.line(img, tuple(a_), tuple(b_), (255, 0, 255), 3, cv2.LINE_AA)

        # 3. where the present steering angle goes (bicycle model from the rear axle, 3 s at 2 m/s)
        a = self.env.agent
        x, y, yaw = a.position[0], a.position[1], a.heading_theta
        hwb = GEM.wheelbase / 2
        rx, ry, th = x - hwb * math.cos(yaw), y - hwb * math.sin(yaw), yaw
        arc = []
        for _ in range(60):
            rx += 0.1 * math.cos(th)
            ry += 0.1 * math.sin(th)
            th += 0.1 * math.tan(steer_road) / GEM.wheelbase
            fx, fy = rx + (hwb + GEM.length / 2) * math.cos(th), ry + (hwb + GEM.length / 2) * math.sin(th)
            arc.append((fx, fy, gz))
        uv, fr = self.project(np.array(arc), H, W, M, P)
        seg = uv[fr].astype(np.int32)
        if len(seg) > 1:
            cv2.polylines(img, [seg], False, (255, 255, 255), 1, cv2.LINE_AA)

        # 4. pedestrians: 0.5 m x 1.75 m boxes
        for xy, vel, r in peds:
            if math.hypot(xy[0] - x, xy[1] - y) > FAR_M:
                continue
            c_, s_ = math.cos(yaw), math.sin(yaw)
            right = np.array([s_, -c_]) * max(r, 0.3)
            corners = np.array([[*(np.asarray(xy) + right), gz], [*(np.asarray(xy) - right), gz],
                                [*(np.asarray(xy) - right), gz + 1.75], [*(np.asarray(xy) + right), gz + 1.75]])
            uv, fr = self.project(corners, H, W, M, P)
            if fr.all():
                x0, y0 = uv.min(0).astype(int)
                x1, y1 = uv.max(0).astype(int)
                cv2.rectangle(img, (x0, y0), (x1, y1), (255, 230, 0), 1, cv2.LINE_AA)
                sp = math.hypot(*vel)
                cv2.putText(img, f"{sp:.1f}m/s", (x0, max(10, y0 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.32,
                            (255, 230, 0), 1, cv2.LINE_AA)

        cv2.putText(img, "front wide cam 110deg | overlay = map + plan (not perception)", (6, H - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 255), 1, cv2.LINE_AA)
        return img
