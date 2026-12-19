"""Named test environments: map layout x sidewalk style x crowd x clutter x GNSS sky.

MetaUrban picks the sidewalk style from the episode seed (pg_map.py: np.random.seed(seed);
np.random.choice over 7 styles), so an environment that wants e.g. narrow tree-lined
paths gets seeds whose style matches. `seeds_for(env, n, start)` does that search.
"""
import math

import numpy as np

SIDEWALK_TYPES = ['Narrow Sidewalk', 'Narrow Sidewalk with Trees', 'Ribbon Sidewalk', 'Neighborhood 1',
                  'Neighborhood 2', 'Medium Commercial', 'Wide Commercial']

ENVIRONMENTS = {
    # name: map (MetaUrban block string or block count), sidewalk styles allowed, crowd, clutter,
    #       gnss profile, min route (m), one-line purpose
    "campus_core": dict(map="X", sidewalks=None, wanderers=12, crossers=4, objects=0.6, gnss="campus", min_route=50,
                        about="4-way intersection, mixed sidewalk styles, moderate foot traffic"),
    "narrow_trees": dict(map="X", sidewalks=["Narrow Sidewalk with Trees", "Ribbon Sidewalk", "Narrow Sidewalk"],
                         wanderers=8, crossers=3, objects=0.8, gnss="campus", min_route=45,
                         about="tight tree-lined paths: tests the 2.5 m width rule and GNSS under canopy"),
    "commercial_busy": dict(map="X", sidewalks=["Medium Commercial", "Wide Commercial"], wanderers=26,
                            crossers=8, objects=0.7, gnss="campus", min_route=50,
                            about="wide commercial frontage, heavy pedestrian load"),
    "residential": dict(map="S", sidewalks=["Neighborhood 1", "Neighborhood 2"], wanderers=5, crossers=2,
                        objects=0.5, gnss="rtk", min_route=45,
                        about="quiet neighbourhood straight, open sky"),
    "t_junction": dict(map="T", sidewalks=None, wanderers=10, crossers=4, objects=0.6, gnss="campus", min_route=45, about="T-junction crossings"),
    "roundabout": dict(map="O", sidewalks=None, wanderers=10, crossers=3, objects=0.6, gnss="campus", min_route=50, about="roundabout: long curved paths and multiple crosswalks"),
    "long_route": dict(map=3, sidewalks=None, wanderers=16, crossers=6, objects=0.6, gnss="campus", min_route=110, about="3 random blocks, >110 m routes"),
    # GNSS stress tests (same geometry as campus_core)
    "gps_outage": dict(map="X", sidewalks=None, wanderers=8, crossers=2, objects=0.6, gnss="outage", min_route=60, about="20 s total GNSS outage mid-route (underpass / canopy)"),
    "no_ntrip": dict(map="X", sidewalks=None, wanderers=8, crossers=2, objects=0.6, gnss="no_ntrip", min_route=60, about="LTE drops NTRIP corrections for 60 s"),
    "no_rtk": dict(map="X", sidewalks=None, wanderers=8, crossers=2, objects=0.6, gnss="no_rtk", min_route=50, about="plain GNSS, no corrections: shows why RTK is required"),
}


def predicted_sidewalk(seed):
    np.random.seed(seed)
    return str(np.random.choice(SIDEWALK_TYPES, p=[1 / 7] * 7))


def seeds_for(env_name, n, start=0):
    allowed = ENVIRONMENTS[env_name]["sidewalks"]
    out, s = [], start
    while len(out) < n:
        if allowed is None or predicted_sidewalk(s) in allowed:
            out.append(s)
        s += 1
    return out


def canopy_raster(statics, cmap, res=1.0):
    """0..1 sky obstruction per cell from tall objects (trees, buildings, poles > 3 m).
    Trees obstruct with a ~3 m footprint; buildings shadow ~10 m (urban canyon)."""
    x0, y0 = cmap.origin
    H, W = cmap.legal.shape
    nx, ny = int(W * cmap.res / res) + 1, int(H * cmap.res / res) + 1
    gx = x0 + (np.arange(nx) + 0.5) * res
    gy = y0 + (np.arange(ny) + 0.5) * res
    X, Y = np.meshgrid(gx, gy)
    can = np.zeros_like(X)
    for o in statics:
        meta = getattr(o, "asset_metainfo", None) or {}
        h = float(meta.get("height", 0) or 0)
        if h < 3.0:
            continue
        p = np.asarray(o.position, float)
        if meta.get("is_building"):
            sig, w = 10.0, 0.9
        else:
            sig, w = 1.5 + 0.12 * h, min(0.9, h / 10.0)   # crown ~3-4 m wide, partial sky block
        can = np.maximum(can, w * np.exp(-((X - p[0]) ** 2 + (Y - p[1]) ** 2) / (2 * sig ** 2)))

    def fn(x, y):
        i = int((y - y0) / res)
        j = int((x - x0) / res)
        if 0 <= i < can.shape[0] and 0 <= j < can.shape[1]:
            return float(can[i, j])
        return 0.0
    return fn, can
