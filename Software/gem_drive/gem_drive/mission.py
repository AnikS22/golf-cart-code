"""Make a mission (route) file for gem_drive.cart.

    # drive the route once by hand in --shadow mode (RTK FIXED), then:
    python -m gem_drive.mission --from-log runs/20270110-101500/log.jsonl -o campus_loop.json
    # or from a CSV of lat,lon[,surface] (e.g. clicked in Google Earth / QGIS):
    python -m gem_drive.mission --from-csv route.csv -o campus_loop.json

Output: {"datum": [lat, lon, h], "waypoints": [{"lat", "lon", "surface"}, ...]} with a
waypoint every --every metres. `surface` is "sidewalk" (fine-tuned model, 5 mph) or
"road" (comma stock model, LSV limit). Edit the file to tag road stretches.
"""
import argparse
import csv
import json
import math

import numpy as np

from .gnss import DATUM, enu_to_geodetic, geodetic_to_enu


def resample(xy, every):
    xy = np.asarray(xy, float)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    s = np.arange(0, seg[-1], every)
    if seg[-1] - s[-1] > every * 0.3:
        s = np.r_[s, seg[-1]]
    return np.c_[np.interp(s, seg, xy[:, 0]), np.interp(s, seg, xy[:, 1])], s


def build(points_xy, surfaces, every=5.0):
    pts, s = resample(points_xy, every)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.asarray(points_xy, float), axis=0), axis=1))]
    surf_idx = np.clip(np.searchsorted(seg, s, side="right") - 1, 0, len(surfaces) - 1)
    wps = []
    for (e, n), i in zip(pts, surf_idx):
        lat, lon, _ = enu_to_geodetic(e, n)
        wps.append(dict(lat=round(lat, 8), lon=round(lon, 8), surface=surfaces[i]))
    return dict(datum=list(DATUM), every_m=every, length_m=round(float(s[-1]), 1), waypoints=wps)


def from_log(path, min_q=4):
    xy = []
    for line in open(path):
        r = json.loads(line)
        if r.get("fix_q") == min_q and r.get("health") in ("OK", "DEGRADED"):
            x, y = r["pose"][:2]
            if not xy or math.hypot(x - xy[-1][0], y - xy[-1][1]) > 0.5:
                xy.append((x, y))
    if len(xy) < 2:
        raise SystemExit(f"{path}: fewer than 2 RTK-fixed poses — was the GNSS fixed while driving?")
    return xy, ["sidewalk"] * len(xy)


def from_csv(path):
    xy, surf = [], []
    for row in csv.reader(open(path)):
        if not row or row[0].strip().lower() in ("lat", "latitude"):
            continue
        e, n, _ = geodetic_to_enu(float(row[0]), float(row[1]))
        xy.append((e, n))
        surf.append(row[2].strip() if len(row) > 2 and row[2].strip() else "sidewalk")
    return xy, surf


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--from-log")
    g.add_argument("--from-csv")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--every", type=float, default=5.0)
    a = ap.parse_args(argv)
    xy, surf = from_log(a.from_log) if a.from_log else from_csv(a.from_csv)
    m = build(xy, surf, a.every)
    open(a.out, "w").write(json.dumps(m, indent=1))
    print(f"{a.out}: {len(m['waypoints'])} waypoints, {m['length_m']} m")


if __name__ == "__main__":
    main()
