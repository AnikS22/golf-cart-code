"""Expert driver for the GEM: rear-axle feedback steering + speed governor + pedestrian yield.

This is the *teacher*: it has ground-truth map and pedestrian positions, and its
driving is what the camera model will learn to imitate (and what the model's
predicted plan gets scored against). Keep it conservative — the cart is a
709 kg vehicle on a path shared with people.
"""
import math

import numpy as np

from .cart import GEM, CartSpec


class ExpertDriver:
    def __init__(self, path, spec: CartSpec = GEM, vmax=None, a_lat=0.8, a_brake=2.0,
                 ped_buffer=2.0, ped_lateral=1.2, horizon_s=4.0, k_y=1.0, k_th=1.6, steer_rate_max=None):
        self.p = path                      # densified REAR-AXLE path: x, y, th, k, s
        self.k_y, self.k_th = k_y, k_th
        self.spec = spec
        self.vmax = vmax or spec.vmax_phase1
        self.a_lat, self.a_brake = a_lat, a_brake
        self.ped_buffer, self.ped_lateral, self.horizon_s = ped_buffer, ped_lateral, horizon_s
        self.idx = 0
        # curvature speed profile, then backward pass for braking into curves / goal
        k = np.abs(self.p[:, 3])
        v = np.minimum(self.vmax, np.sqrt(a_lat / np.maximum(k, 1e-3)))
        ds = np.diff(self.p[:, 4], prepend=0)
        if steer_rate_max:
            # A real steering column has a finite slew rate (road-wheel rad/s). Where the
            # path's steering angle changes quickly with distance, the cart must be slow
            # enough that d(delta)/dt = d(delta)/ds * v stays within ~70% of that rate.
            delta = np.arctan(spec.wheelbase * self.p[:, 3])
            ddelta = np.abs(np.gradient(delta, self.p[:, 4]))
            ddelta = np.convolve(ddelta, np.ones(9) / 9, mode="same")   # look a few points ahead/behind
            v = np.minimum(v, np.maximum(0.6, 0.7 * steer_rate_max / np.maximum(ddelta, 1e-3)))
        v[-1] = 0.0
        for i in range(len(v) - 2, -1, -1):
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * 0.6 * ds[i + 1]))
        self.vprof = v
        self.i_err = 0.0
        self.reason = ""
        self.pass_slow, self.pass_gap, self.v_pass = False, 0.6, 0.8

    # ---- path tracking ----
    def _nearest(self, xy):
        lo, hi = max(0, self.idx - 20), min(len(self.p), self.idx + 80)
        d = np.linalg.norm(self.p[lo:hi, :2] - xy, axis=1)
        self.idx = lo + int(np.argmin(d))
        return self.idx, float(d.min())

    def cross_track(self, xy):
        """xy = rear axle."""
        return self._nearest(np.asarray(xy))[1]

    def _errors(self, rear, heading, i):
        """Signed lateral error (left of path +), heading error, path curvature at i
        (interpolated between i and the next point for smoothness)."""
        x, y, th, k = self.p[i, :4]
        dx, dy = rear[0] - x, rear[1] - y
        e_y = -math.sin(th) * dx + math.cos(th) * dy
        e_th = (heading - th + math.pi) % (2 * math.pi) - math.pi
        return e_y, e_th, float(k)

    @property
    def remaining(self):
        return float(self.p[-1, 4] - self.p[self.idx, 4])

    def act(self, pos, heading, speed, peds=()):
        """pos: centre (x,y); heading rad; speed m/s; peds: list of (xy, vel_xy, radius).
        Returns (steer in [-1,1], throttle/brake in [-1,1], target speed)."""
        sp = self.spec
        c, s = math.cos(heading), math.sin(heading)
        rear = np.array(pos) - np.array([c, s]) * sp.wheelbase / 2
        i, _ = self._nearest(rear)

        # Rear-axle feedback law (Samson / "rear-wheel feedback", Paden et al. 2016 §V.B):
        # curvature feed-forward from the plan + heading and lateral error feedback.
        # Unlike pure pursuit it does not cut corners — what clipped poles in tight turns.
        e_y, e_th, kap = self._errors(rear, heading, i)
        v = max(speed, 0.5)
        omega = (v * kap * math.cos(e_th) / max(1 - kap * e_y, 0.2)
                 - self.k_y * v * e_y * (math.sin(e_th) / e_th if abs(e_th) > 1e-4 else 1.0)
                 - self.k_th * v * e_th)
        delta = math.atan(sp.wheelbase * omega / v)
        steer = float(np.clip(delta / math.radians(sp.max_steer_deg), -1, 1))

        # speed target: profile, then pedestrian yield
        v_tgt = float(self.vprof[i])
        self.reason = "path"
        self.pass_slow = False
        stop_s = self._ped_conflict(i, speed, peds)
        if self.pass_slow and v_tgt > self.v_pass:
            v_tgt, self.reason = self.v_pass, "pass slowly"
        if stop_s is not None:
            # distance available to stop before the conflict, keep ped_buffer
            room = max(0.0, stop_s - self.ped_buffer)
            v_ped = math.sqrt(2 * self.a_brake * room) if room > 0.3 else 0.0
            if v_ped < v_tgt:
                v_tgt, self.reason = v_ped, "yield"

        # longitudinal PI → throttle / brake
        err = v_tgt - speed
        self.i_err = float(np.clip(self.i_err + err * 0.05, -1, 1))
        u = 0.6 * err + 0.3 * self.i_err
        if v_tgt < 0.05 and speed < 0.3:
            u = -1.0
        return steer, float(np.clip(u, -1, 1)), v_tgt

    def _ped_conflict(self, i, speed, peds):
        """Arc-length (from cart front) of the first point on the upcoming path that a
        pedestrian occupies now or will within horizon_s (constant-velocity prediction)."""
        if not peds:
            return None
        sp = self.spec
        s0 = self.p[i, 4]
        look = max(8.0, speed * self.horizon_s + 6.0)
        j = int(np.searchsorted(self.p[:, 4], s0 + look))
        seg = self.p[i:j + 1:2]
        if len(seg) == 0:
            return None
        half = sp.width / 2 + self.ped_lateral
        best = None
        ts = np.linspace(0, self.horizon_s, 9)
        for xy, vel, r in peds:
            if np.linalg.norm(vel) < 0.2:
                # standing person: pass at walking pace if the cart body clears them by
                # >= pass_gap, instead of waiting forever for someone who isn't moving
                dmin = float(np.min(np.linalg.norm(seg[:, :2] - np.asarray(xy)[None], axis=1)))
                if dmin < half + r and dmin > sp.width / 2 + self.pass_gap + r:
                    self.pass_slow = True
                    continue
            traj = np.asarray(xy)[None] + ts[:, None] * np.asarray(vel)[None]
            d = np.linalg.norm(seg[:, None, :2] - traj[None], axis=2)   # path x time
            hit = np.nonzero((d < half + r).any(axis=1))[0]
            if len(hit):
                sh = seg[hit[0], 4] - s0 - (sp.wheelbase / 2 + sp.length / 2)  # from front bumper
                best = sh if best is None else min(best, sh)
        return best
