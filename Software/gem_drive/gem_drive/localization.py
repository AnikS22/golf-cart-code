"""EKF: GNSS (NMEA GGA/RMC/GST + UBX RELPOSNED) + IMU yaw rate + J1939 wheel speed.

State  [x, y, yaw, v, gyro_bias]  — vehicle centre (base_link), sim/ENU frame.
Inputs are the raw strings/frames the receivers emit, parsed with gnss.parse_*,
so the same code runs in the sim and on the cart (io_gnss.py feeds it the serial stream).

Measurement handling
  * position is the FRONT antenna (lever arm +0.60 m along heading), R from GST
  * heading from RELPOSNED (compass, 0=N clockwise) -> yaw = 90deg - heading
  * speed from RMC SOG; J1939 speed (whole mph, 0.45 m/s steps) as a weak extra
  * chi-square gating on position (rejects multipath jumps); 15 rejections in a
    row (1.5 s) -> accept with inflated R to re-converge after a long outage
Health (consumed by the supervisor): OK / DEGRADED / LOST from the position
covariance and the time since the last accepted fix.
"""
import math

import numpy as np

from .gnss import ANT1_X, geodetic_to_enu, parse_nmea, parse_ubx

CHI2_2DOF_999 = 13.8


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Ekf:
    def __init__(self):
        self.x = np.zeros(5)
        self.P = np.diag([1e4, 1e4, 10.0, 1.0, 1e-4])
        self.initialised = False
        self.have_yaw = False
        self.t = None
        self.last_fix_t = -1e9
        self.fix_q = 0
        self.gst = (5.0, 5.0)
        self.rejects = 0
        self.stats = dict(pos_upd=0, pos_rej=0, hdg_upd=0)
        self._pending_gga = None
        self.last_rtk_fixed_t = -1e9
        self.rtk_since = None          # start of the current continuous RTK-fixed run

    # -------------------------------------------------- predict
    def predict(self, t, yaw_rate_meas):
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        self.t = t
        if dt <= 0:
            return
        x, y, th, v, bg = self.x
        w = yaw_rate_meas - bg
        c, s = math.cos(th), math.sin(th)
        self.x = np.array([x + v * c * dt, y + v * s * dt, wrap(th + w * dt), v, bg])
        F = np.eye(5)
        F[0, 2], F[0, 3] = -v * s * dt, c * dt
        F[1, 2], F[1, 3] = v * c * dt, s * dt
        F[2, 4] = -dt
        Q = np.diag([0.02 * dt, 0.02 * dt, (0.01 ** 2) * dt + 1e-6, (0.8 ** 2) * dt, (2e-4 ** 2) * dt])
        self.P = F @ self.P @ F.T + Q

    def _update(self, z, h, H, R, angle_idx=None, gate=None):
        y = z - h
        if angle_idx is not None:
            y[angle_idx] = wrap(y[angle_idx])
        S = H @ self.P @ H.T + R
        Si = np.linalg.inv(S)
        d2 = float(y @ Si @ y)
        if gate is not None and d2 > gate:
            return False
        K = self.P @ H.T @ Si
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(5) - K @ H) @ self.P
        return True

    # -------------------------------------------------- measurements
    def on_nmea(self, t, line):
        typ, d = parse_nmea(line)
        if typ == "GST":
            self.gst = (d["sig_lat"], d["sig_lon"])
            if self._pending_gga:
                self._pos_update(t, *self._pending_gga)
                self._pending_gga = None
        elif typ == "GGA":
            if d["q"] == 4 and self.fix_q != 4:
                self.rtk_since = t
                # fix just improved: the state still holds the old float/DGNSS bias with a
                # falsely small covariance — reopen it so the cm-level fix is absorbed
                self.P[0, 0] = max(self.P[0, 0], 0.5 ** 2)
                self.P[1, 1] = max(self.P[1, 1], 0.5 ** 2)
            elif d["q"] != 4:
                self.rtk_since = None
            self.fix_q = d["q"]
            if d["q"] > 0 and d["lat"] is not None:
                e, n, _ = geodetic_to_enu(d["lat"], d["lon"])
                # receiver latency: the fix is for time `tod`; carry it to now along the motion
                lag = (t - d["tod"]) % 86400 if d["tod"] is not None else 0.0
                if 0.0 < lag < 0.5 and self.initialised:
                    e += self.x[3] * math.cos(self.x[2]) * lag
                    n += self.x[3] * math.sin(self.x[2]) * lag
                self._pending_gga = (e, n, d["q"])     # wait for this epoch's GST (accuracy)
        elif typ == "RMC" and d["valid"] and self.initialised:
            H = np.zeros((1, 5)); H[0, 3] = 1
            self._update(np.array([d["sog"]]), np.array([self.x[3]]), H, np.array([[0.06 ** 2]]))

    def _pos_update(self, t, e, n, q):
        sig = max(self.gst[0], self.gst[1], 0.01)
        if not self.initialised:
            self.x[0], self.x[1] = e, n                # yaw unknown yet: lever arm ignored once
            self.P[0, 0] = self.P[1, 1] = sig ** 2 + 0.36
            self.initialised = True
            self.last_fix_t = t
            return
        x, y, th = self.x[:3]
        c, s = math.cos(th), math.sin(th)
        h = np.array([x + ANT1_X * c, y + ANT1_X * s])
        H = np.zeros((2, 5))
        H[0, 0] = H[1, 1] = 1
        H[0, 2], H[1, 2] = -ANT1_X * s, ANT1_X * c
        R = np.eye(2) * sig ** 2
        ok = self._update(np.array([e, n]), h, H, R, gate=CHI2_2DOF_999)
        if not ok:
            self.rejects += 1
            self.stats["pos_rej"] += 1
            if self.rejects >= 15:
                ok = self._update(np.array([e, n]), h, H, R * 9)
        if ok:
            self.rejects = 0
            self.last_fix_t = t
            if q == 4:
                self.last_rtk_fixed_t = t
            self.stats["pos_upd"] += 1

    def on_ubx(self, t, frame):
        typ, d = parse_ubx(frame)
        if typ != "RELPOSNED" or not d["heading_valid"]:
            return
        yaw = wrap(math.radians(90.0 - d["heading_deg"]))
        sig = math.radians(max(d["acc_heading_deg"], 0.3))
        if not self.have_yaw:
            self.x[2], self.P[2, 2], self.have_yaw = yaw, sig ** 2, True
            return
        H = np.zeros((1, 5)); H[0, 2] = 1
        if self._update(np.array([yaw]), np.array([self.x[2]]), H, np.array([[sig ** 2]]), angle_idx=0,
                        gate=16.0):
            self.stats["hdg_upd"] += 1

    def on_wheel_speed(self, v_mps):
        if not self.initialised:
            return
        H = np.zeros((1, 5)); H[0, 3] = 1
        self._update(np.array([v_mps]), np.array([self.x[3]]), H, np.array([[0.35 ** 2]]))

    # -------------------------------------------------- outputs
    @property
    def pos_sigma(self):
        return float(math.sqrt(max(self.P[0, 0], self.P[1, 1])))

    def health(self, t):
        """OK needs RTK FIXED within the last second: a float / DGNSS / single fix
        carries a slowly drifting bias the covariance cannot see (it looks
        precise while being 0.5-3 m off), which is a sidewalk's whole width.
        DEGRADED = float/DGNSS or short dead-reckoning; LOST = beyond that."""
        if not (self.initialised and self.have_yaw):
            return "LOST"
        s, age = self.pos_sigma, t - self.last_fix_t
        if (t - self.last_rtk_fixed_t < 1.0 and s < 0.25 and self.rtk_since is not None
                and t - self.rtk_since > 2.0):
            return "OK"
        if age > 3.0 or s > 1.0 or self.fix_q in (0, 1):
            return "LOST"
        return "DEGRADED"

    def pose(self):
        return float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3])
