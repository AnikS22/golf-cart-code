"""Navigation from the GPS mission only (deployable): the route polyline and the
turn intent ("desire") the camera model is conditioned on at forks and corners.
Like comma's navigation input, it says WHICH WAY to go, never where the sidewalk
edge or an obstacle is."""
import math

import numpy as np

from .gnss import geodetic_to_enu


def route_from_mission(mission):
    return np.array([geodetic_to_enu(w["lat"], w["lon"])[:2] for w in mission["waypoints"]])


def desire_from_route(route_xy, pos, yaw, look=(4.0, 14.0), thresh_deg=35.0):
    """Navigation intent from the mission polyline (what GPS + the route say), used by
    BOTH the teacher's data and the deployed stack: turnLeft / turnRight / none."""
    route_xy = np.asarray(route_xy)
    d = np.linalg.norm(route_xy - np.asarray(pos)[None], axis=1)
    i = int(np.argmin(d))
    seg = np.cumsum(np.r_[0, np.linalg.norm(np.diff(route_xy[i:], axis=0), axis=1)])
    if seg[-1] < look[0] + 1:
        return "none"
    j0 = i + int(np.searchsorted(seg, look[0]))
    j1 = i + min(len(seg) - 1, int(np.searchsorted(seg, look[1])))
    a = route_xy[min(j1, len(route_xy) - 1)] - route_xy[min(j0, len(route_xy) - 1)]
    h = math.atan2(a[1], a[0])
    dh = math.degrees((h - yaw + math.pi) % (2 * math.pi) - math.pi)
    return "turnLeft" if dh > thresh_deg else "turnRight" if dh < -thresh_deg else "none"
