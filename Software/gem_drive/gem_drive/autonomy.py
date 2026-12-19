"""The deployable driving stack: cameras + GPS route + ego state -> steering angle + speed.

It sees exactly what the cart will have:
  SensorFrame  narrow/wide camera frames (comma model frames), wheel speed, measured
               steering angle, EKF pose + health (from the GNSS/IMU stack)
  Mission      the GPS route: WGS84 waypoints, each tagged with the surface the route
               map says it is on ("sidewalk" or "road"; on the real cart from the
               campus route map / OSM highway tags)

It never sees the simulator's map, objects or pedestrians: obstacles and the
sidewalk only reach it through the camera model. test_boundary.py enforces that
this module imports nothing from gemsys.privileged, gemsw.cart_map or gemsw.peds.

Mode arbitration, as designed:
  road      -> comma's stock model (unchanged weights), LSV speed limit
  sidewalk  -> our fine-tuned copy of the same network, 5 mph
The two networks run side by side so the incoming one has a warm temporal context
at the handover. The switch needs the surface tag to hold for 2 s, and the speed
has to come down to the sidewalk limit before the sidewalk model takes the wheel.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from .spec import GEM

from .gnss import geodetic_to_enu
from .nav import desire_from_route
from .policy import CommaPolicy

LIMITS = {"sidewalk": GEM.vmax_phase1, "road": GEM.vmax_lsv}
MAX_STEER = math.radians(GEM.max_steer_deg)


@dataclass
class SensorFrame:
    t: float
    yuv_narrow: np.ndarray        # (6, 128, 256) uint8
    yuv_wide: np.ndarray
    v_ego: float                  # m/s (J1939 wheel speed / EKF)
    steer_meas: float             # road-wheel rad, + left (STEER_STATUS)
    pose: tuple                   # EKF (x, y, yaw) in the mission ENU frame
    loc_health: str               # OK / DEGRADED / LOST


@dataclass
class Decision:
    road_angle: float = 0.0
    v_target: float = 0.0
    mode: str = "sidewalk"
    desire: str = "none"
    reason: str = ""
    out: object = None            # PolicyOut of the active model (plan/edges/lead for the HUD)
    flags: dict = field(default_factory=dict)


class Autonomy:
    def __init__(self, mission, sidewalk_weights, hz=5.0, frame_skip=1, road_weights=None):
        self.route = np.array([geodetic_to_enu(w["lat"], w["lon"])[:2] for w in mission["waypoints"]])
        self.surface = [w.get("surface", "sidewalk") for w in mission["waypoints"]]
        self.goal = self.route[-1]
        self.models = {"sidewalk": CommaPolicy(sidewalk_weights, frame_skip=frame_skip, hz=hz)}
        if "road" in self.surface:
            self.models["road"] = CommaPolicy(road_weights, frame_skip=frame_skip, hz=hz)
        self.mode = self.surface[0]
        self.pending, self.pending_t = None, 0.0
        self.last = Decision(mode=self.mode)

    def _surface_here(self, xy):
        i = int(np.argmin(np.linalg.norm(self.route - np.asarray(xy)[None], axis=1)))
        return self.surface[i]

    def step(self, s: SensorFrame) -> Decision:
        d = Decision()
        x, y, yaw = s.pose
        nav_ok = s.loc_health in ("OK", "DEGRADED")
        d.desire = desire_from_route(self.route, (x, y), yaw) if nav_ok else "none"

        # ---- mode arbitration (route surface tag, 2 s hysteresis, slow down before handing over)
        want = self._surface_here((x, y)) if nav_ok else self.mode
        if want != self.mode and want in self.models:
            if self.pending != want:
                self.pending, self.pending_t = want, s.t
            if s.t - self.pending_t > 2.0 and s.v_ego <= LIMITS[want] + 0.2:
                self.mode, self.pending = want, None
        else:
            self.pending = None

        outs = {m: p.step(s.yuv_narrow, s.yuv_wide, s.v_ego, d.desire) for m, p in self.models.items()}
        o = outs[self.mode]
        d.mode, d.out = self.mode, o
        # comma's curvature is + = RIGHT; our road-wheel angle is + = LEFT
        d.road_angle = float(np.clip(-math.atan(o.curvature * GEM.wheelbase), -MAX_STEER, MAX_STEER))
        v = float(np.clip(o.v_target, 0.0, LIMITS[self.mode]))
        d.reason = f"{self.mode} model"
        if self.pending:
            v = min(v, LIMITS[self.pending])
            d.reason = f"handover to {self.pending} model"

        # ---- perception-based guards (all from the model's own outputs)
        lead_now = o.lead_prob[0] > 0.5
        if lead_now:
            gap = float(o.lead[0, 0, 0]) - GEM.length / 2 - 1.0
            v_lead = math.sqrt(max(0.0, 2 * 1.5 * gap)) if gap > 0.3 else 0.0
            if v_lead < v:
                v, d.reason = v_lead, f"yield: pedestrian {o.lead[0, 0, 0]:.1f} m (model)"
        unc = float(np.mean(o.plan_std[8:20, 1]))            # lateral uncertainty over 0.6-3.5 s
        d.flags["plan_sigma_y"] = unc
        if unc > 0.6:
            v = min(v, 0.8)
            d.reason += " | low confidence"
        # ---- mission end, from GPS
        if nav_ok:
            dist_goal = float(np.hypot(*(self.goal - np.array([x, y]))))
            d.flags["goal_m"] = dist_goal
            if dist_goal < 2.5:
                v, d.reason = 0.0, "arrived (GPS)"
            elif dist_goal < 8:
                v = min(v, math.sqrt(2 * 0.6 * max(0.0, dist_goal - 2.0)))
        d.v_target = v
        self.last = d
        return d
