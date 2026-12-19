"""Where a golf cart may drive, and how to get there.

CartMap rasterises MetaUrban's map into a 0.1 m grid of *cart-legal* surface:

    legal   = clear sidewalk zone ("sidewalks")  +  crosswalks
    illegal = road lanes, furnishing strip (trees/poles/benches), grass buffer,
              lawns/building frontage, and every static object footprint

Then a distance transform gives clearance (m) to the nearest illegal cell, and
HybridAStar plans a forward-only REAR-AXLE path in (x, y, heading) using the cart's real
bicycle kinematics (wheelbase, max steer → min turn radius 3.4 m), checking the
full 5-circle footprint against clearance. A path that only a point robot could
follow (MetaUrban's own ORCA route) is never produced.
"""
import heapq
import math

import cv2
import numpy as np
from scipy import ndimage

from .cart import GEM, CartSpec

LEGAL_KEYS = ("sidewalks", "crosswalks")
RES = 0.1  # m / cell


_HULL_CACHE = {}


def _model_low_hull(model, origin, z_max):
    """Convex hull (origin-frame xy) of the model's vertices below z_max, or None."""
    from panda3d.core import GeomVertexReader
    pts = []
    for gnp in model.findAllMatches("**/+GeomNode"):
        mat = gnp.getMat(origin)
        node = gnp.node()
        for gi in range(node.getNumGeoms()):
            vdata = node.getGeom(gi).getVertexData()
            n = vdata.getNumRows()
            if n == 0:
                continue
            step = max(1, n // 20000)                    # plenty for a hull
            r = GeomVertexReader(vdata, "vertex")
            for row in range(0, n, step):
                r.setRow(row)
                v = mat.xformPoint(r.getData3())
                if v[2] < z_max:
                    pts.append((v[0], v[1]))
    if len(pts) < 3:
        return None
    return cv2.convexHull(np.asarray(pts, np.float32)).reshape(-1, 2).astype(float)


def visual_footprint(o, z_max=2.1):
    """World-frame polygon of the part of a static object's RENDERED model below z_max
    (trunks, low branches, bases). None if the object has no loaded model."""
    origin = getattr(o, "origin", None)
    meta = getattr(o, "asset_metainfo", None)
    if origin is None or meta is None:
        return None
    models = [c for c in origin.getChildren() if c.node().getNumChildren() or c.findAllMatches("**/+GeomNode")]
    models = [m for m in models if m.findAllMatches("**/+GeomNode").getNumPaths()]
    if not models:
        return None
    key = (meta.get("filename"), round(float(meta.get("scale", 1)), 4), round(float(meta.get("hshift", 0)), 3),
           round(float(meta.get("pos0", 0)), 3), round(float(meta.get("pos1", 0)), 3), round(z_max, 2))
    if key not in _HULL_CACHE:
        hulls = [h for h in (_model_low_hull(m, origin, z_max) for m in models) if h is not None]
        _HULL_CACHE[key] = None if not hulls else cv2.convexHull(
            np.concatenate(hulls).astype(np.float32)).reshape(-1, 2).astype(float)
    local = _HULL_CACHE[key]
    if local is None:
        return None
    from panda3d.core import Point3
    M = origin.getMat(origin.getTop())                   # exact origin -> world transform
    return np.array([[M.xformPoint(Point3(x, y, 0))[0], M.xformPoint(Point3(x, y, 0))[1]] for x, y in local])


class CartMap:
    def __init__(self, current_map, static_objects=(), spec: CartSpec = GEM, margin=0.30,
                 res=RES, min_path_width=None, ramp_len=8.0, physics_world=None):
        self.spec, self.res, self.margin = spec, res, margin
        polys = {k: [np.asarray(v["polygon"], float) for v in getattr(current_map, k).values()]
                 for k in LEGAL_KEYS}
        allpts = np.concatenate([p for ps in polys.values() for p in ps])
        self.origin = allpts.min(0) - 5.0
        size = np.ceil((allpts.max(0) + 5.0 - self.origin) / res).astype(int)
        self.W, self.H = int(size[0]), int(size[1])

        legal = np.zeros((self.H, self.W), np.uint8)
        for ps in polys.values():
            for p in ps:
                cv2.fillPoly(legal, [self.w2g(p).astype(np.int32).reshape(-1, 1, 2)], 1)

        # Curb ramps: MetaUrban leaves the furnishing strip + grass buffer between each
        # crosswalk and the clear sidewalk. Real campuses have a ramp there. Extend each
        # crosswalk along its long axis, but only across those roadside strips.
        roadside = np.zeros_like(legal)
        for k in ("sidewalks_near_road", "sidewalks_near_road_buffer"):
            for v in getattr(current_map, k).values():
                cv2.fillPoly(roadside, [self.w2g(np.asarray(v["polygon"], float)).astype(np.int32).reshape(-1, 1, 2)], 1)
        ramps = np.zeros_like(legal)
        for p in polys["crosswalks"]:
            (cx, cy), (w, h), ang = cv2.minAreaRect(p.astype(np.float32))
            if w >= h:
                w += 2 * ramp_len
            else:
                h += 2 * ramp_len
            box = cv2.boxPoints(((cx, cy), (w, h), ang))
            cv2.fillPoly(ramps, [self.w2g(box).astype(np.int32).reshape(-1, 1, 2)], 1)
        legal |= ramps & roadside

        # Curbs: sidewalks/lawns are a 0.15 m slab, crosswalks/road are at z=0, and
        # MetaUrban has no curb ramps. Driving ALONG a curb edge makes Bullet's raycast
        # wheels catch the slab side and rail the cart along it. A real driver crosses a
        # curb roughly head-on, at a crosswalk. Build a height map around crosswalks
        # (raycasts) and let pose_ok() allow footprint-over-curb only near-perpendicular.
        self.curb_dist = None
        if physics_world is not None:
            band = np.zeros_like(legal)
            for p in polys["crosswalks"]:
                cv2.fillPoly(band, [self.w2g(p).astype(np.int32).reshape(-1, 1, 2)], 1)
            band = ndimage.binary_dilation(band, iterations=int(3.0 / res)) & legal.astype(bool)
            self._build_curbs(physics_world, band, legal.astype(bool))

        # static objects (benches, bins, trees, poles...) are obstacles wherever they sit
        self.objects = []
        self.visual_hulls = []
        for o in static_objects:
            L, Wd = float(getattr(o, "LENGTH", 0.5) or 0.5), float(getattr(o, "WIDTH", 0.5) or 0.5)
            pos = np.asarray(o.position, float)
            hd = float(getattr(o, "heading_theta", 0.0))
            self.objects.append((pos, L, Wd, hd))
            box = cv2.boxPoints(((float(pos[0]), float(pos[1])), (L, Wd), math.degrees(hd)))
            cv2.fillPoly(legal, [self.w2g(box).astype(np.int32).reshape(-1, 1, 2)], 0)
            # MetaUrban's box is the model's overall bounding box (for a tree: the canopy),
            # but the RENDERED trunk can stand metres from its centre. Also block what the
            # cart can actually hit: the model's geometry below cart height.
            hull = visual_footprint(o, z_max=spec.height + 0.1)
            if hull is not None:
                self.visual_hulls.append(hull)
                cv2.fillPoly(legal, [self.w2g(hull).astype(np.int32).reshape(-1, 1, 2)], 0)
        self.legal = legal.astype(bool)

        # clearance (m) from each cell to nearest non-legal cell
        self.clear = ndimage.distance_transform_edt(self.legal) * res
        offs, r = spec.footprint_circles(5)
        self.circle_offs, self.circle_r = offs, r
        self.need = r + margin  # every footprint circle must have this much clearance

        # "golf-cart-legal" corridor: path must be at least this wide to be used at all
        # (default = cart width + 2*margin + 0.5 m to pass a pedestrian ≈ 2.5 m)
        self.min_path_width = min_path_width or (spec.width + 2 * margin + 0.5)
        self.too_narrow = self.legal & (self._local_width() < self.min_path_width)
        # plan only on corridors wide enough for the cart: recompute clearance without them
        self.usable = self.legal & ~self.too_narrow
        self.clear = ndimage.distance_transform_edt(self.usable) * res
        self._grad = np.gradient(ndimage.gaussian_filter(self.clear, 10))

    def _build_curbs(self, physics_world, band, legal, step=0.3, slab=0.15, max_cross_deg=35.0):
        from panda3d.core import Point3
        world = physics_world.dynamic_world
        f = max(1, int(round(step / self.res)))
        H, W = band[::f, ::f].shape
        hmap = np.full((H, W), slab, np.float32)      # default: everything legal is slab
        ys, xs = np.nonzero(band[::f, ::f])
        for gy, gx in zip(ys, xs):
            x, y = self.g2w((gx * f, gy * f))
            r = world.rayTestAll(Point3(x, y, 3.0), Point3(x, y, -1.0))
            zs = [h.getHitPos()[2] for h in r.getHits() if h.getNode().getName() != "GROUND"]
            hmap[gy, gx] = max(zs) if zs else 0.0
        edge = (ndimage.maximum_filter(hmap, 3) - ndimage.minimum_filter(hmap, 3)) > 0.05
        sm = ndimage.gaussian_filter(hmap, 1.5)
        gy_, gx_ = np.gradient(sm)
        up = lambda a: cv2.resize(a.astype(np.float32), (self.W, self.H), interpolation=cv2.INTER_NEAREST)[: self.H, : self.W]
        curb = up(edge) > 0.5
        curb &= ndimage.binary_dilation(legal, iterations=3)
        self.curb = curb
        self.height = up(hmap)
        nrm = np.arctan2(up(gy_), up(gx_))
        d, idx = ndimage.distance_transform_edt(~curb, return_indices=True)
        self.curb_dist = d * self.res
        self.curb_normal = nrm[idx[0], idx[1]]           # normal of the NEAREST curb cell
        self.cos_cross = math.cos(math.radians(max_cross_deg))

    def _curb_ok(self, x, y, th):
        """Footprint circle at (x,y) heading th: if it overlaps a curb, the cart must be
        crossing it within max_cross_deg of perpendicular."""
        gx = int((x - self.origin[0]) / self.res + 0.5)
        gy = int((y - self.origin[1]) / self.res + 0.5)
        if not (0 <= gx < self.W and 0 <= gy < self.H):
            return False
        if self.curb_dist[gy, gx] > self.circle_r:
            return True
        return abs(math.cos(th - self.curb_normal[gy, gx])) >= self.cos_cross

    # ---------------- coordinates ----------------
    def w2g(self, xy):
        xy = np.asarray(xy, float)
        return (xy - self.origin) / self.res

    def g2w(self, ij):
        return np.asarray(ij, float) * self.res + self.origin

    def clearance_at(self, xy):
        x = int((xy[0] - self.origin[0]) / self.res + 0.5)   # hot path: plain floats
        y = int((xy[1] - self.origin[1]) / self.res + 0.5)
        if 0 <= x < self.W and 0 <= y < self.H:
            return float(self.clear[y, x])
        return 0.0

    def _local_width(self):
        """Approximate corridor width at each legal cell = 2 * max clearance of the
        medial axis nearby (max filter of clearance over a radius of ~that clearance)."""
        k = int(round(3.0 / self.res))
        return 2 * ndimage.maximum_filter(self.clear, size=k)

    # ---------------- footprint checks ----------------
    def pose_ok(self, x, y, th, extra=0.0):
        """(x, y) is the REAR AXLE (planner/controller reference point)."""
        c, s = math.cos(th), math.sin(th)
        hw = self.spec.wheelbase / 2          # rear axle -> vehicle centre
        x, y = x + hw * c, y + hw * s
        for o in self.circle_offs:
            px, py = x + o * c, y + o * s
            if self.clearance_at((px, py)) < self.need + extra:
                return False
            if self.curb_dist is not None and not self._curb_ok(px, py, th):
                return False
        return True

    def footprint_legal(self, x, y, th):
        """True if the cart's actual rectangle lies on legal surface (no margin).
        Used as the 'drove off the path' metric."""
        hl, hw = self.spec.length / 2, self.spec.width / 2
        c, s = math.cos(th), math.sin(th)
        for a in np.linspace(-hl, hl, 7):
            for b in (-hw, 0.0, hw):
                px, py = x + a * c - b * s, y + a * s + b * c
                g = self.w2g((px, py))
                gx, gy = int(g[0]), int(g[1])
                if not (0 <= gx < self.W and 0 <= gy < self.H) or not self.legal[gy, gx]:
                    return False
        return True

    def sample_pose(self, rng, extra=0.6, tries=5000):
        ys, xs = np.nonzero(self.clear >= self.need + extra)
        for _ in range(tries):
            i = rng.integers(len(xs))
            x, y = self.g2w((xs[i], ys[i]))
            # align with the path: perpendicular to the clearance gradient, random direction
            gy, gx = self._grad[0][ys[i], xs[i]], self._grad[1][ys[i], xs[i]]
            th = math.atan2(gx, -gy) if (gx or gy) else rng.uniform(-math.pi, math.pi)
            th += math.pi * rng.integers(2) + rng.normal(0, 0.1)
            # sampled point is the vehicle centre; return the rear-axle pose
            rx, ry = x - self.spec.wheelbase / 2 * math.cos(th), y - self.spec.wheelbase / 2 * math.sin(th)
            if self.pose_ok(rx, ry, th, extra=0.2):
                return float(rx), float(ry), float(th)
        raise RuntimeError("no free pose")


class HybridAStar:
    """Forward-only Hybrid A* for the GEM (Dolgov et al. 2008, simplified).

    State lattice: 0.5 m cells x 72 heading bins; primitives = arcs of length `step`
    at 5 steering angles across ±max_steer. Heuristic = 2D Dijkstra distance on the
    clearance-feasible grid (admissible, and makes the search fast). Cost adds a
    centring term so the cart keeps to the middle of the path, and a steering-change
    term for smooth driving.
    """

    def __init__(self, cmap: CartMap, step=0.8, n_steer=5, xy_res=0.5, n_heading=72,
                 w_center=1.5, w_steer=0.3, w_switch=0.5):
        self.m, self.step = cmap, step
        sp = cmap.spec
        # plan at 90% lock so the tracking controller keeps steering authority in turns
        smax = 0.9 * math.radians(sp.max_steer_deg)
        self.steers = np.linspace(-smax, smax, n_steer)
        self.L = sp.wheelbase
        self.xy_res, self.nh = xy_res, n_heading
        self.w_center, self.w_steer, self.w_switch = w_center, w_steer, w_switch

    def _heuristic_grid(self, goal):
        m = self.m
        f = int(round(self.xy_res / m.res))
        free = m.clear[::f, ::f] >= m.circle_r * 0.8  # slightly optimistic → admissible-ish
        gx, gy = (m.w2g(goal[:2]) / f).astype(int)
        H, W = free.shape
        dist = np.full((H, W), np.inf)
        if not (0 <= gx < W and 0 <= gy < H):
            return dist, f
        dist[gy, gx] = 0
        pq = [(0.0, gx, gy)]
        nb = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        while pq:
            d, x, y = heapq.heappop(pq)
            if d > dist[y, x]:
                continue
            for dx, dy, c in nb:
                nx, ny = x + dx, y + dy
                if 0 <= nx < W and 0 <= ny < H and free[ny, nx]:
                    nd = d + c * self.xy_res
                    if nd < dist[ny, nx]:
                        dist[ny, nx] = nd
                        heapq.heappush(pq, (nd, nx, ny))
        return dist, f

    def plan(self, start, goal, goal_tol=1.5, max_iter=200000):
        m = self.m
        hgrid, f = self._heuristic_grid(goal)

        def h(x, y):
            g = (m.w2g((x, y)) / f).astype(int)
            if 0 <= g[1] < hgrid.shape[0] and 0 <= g[0] < hgrid.shape[1]:
                return hgrid[g[1], g[0]]
            return np.inf

        def key(x, y, th):
            return (int(x // self.xy_res), int(y // self.xy_res), int(((th % (2 * math.pi)) / (2 * math.pi)) * self.nh) % self.nh)

        sx, sy, sth = start
        if math.isinf(h(sx, sy)):
            return None
        nodes = {0: (sx, sy, sth, 0.0, None, 0.0)}  # id -> x,y,th,g,parent,steer
        pq = [(h(sx, sy), 0)]
        closed = {}
        nid = 1
        for _ in range(max_iter):
            if not pq:
                return None
            _, i = heapq.heappop(pq)
            x, y, th, g, par, st0 = nodes[i]
            k = key(x, y, th)
            if k in closed:
                continue
            closed[k] = i
            if math.hypot(x - goal[0], y - goal[1]) < goal_tol:
                path = []
                while i is not None:
                    x, y, th, _, i, st = nodes[i]
                    path.append((x, y, th, st))
                return np.array(path[::-1])
            for st in self.steers:
                # integrate the arc in 4 sub-steps, check footprint at each
                nx, ny, nth, ok, cen = x, y, th, True, 0.0
                ds = self.step / 4
                for _ in range(4):
                    nx += ds * math.cos(nth)
                    ny += ds * math.sin(nth)
                    nth += ds / self.L * math.tan(st)
                    if not m.pose_ok(nx, ny, nth):
                        ok = False
                        break
                    cen += 1.0 / max(m.clearance_at((nx, ny)), 0.3)
                if not ok or key(nx, ny, nth) in closed:
                    continue
                ng = (g + self.step + self.w_center * cen * ds + self.w_steer * abs(st) * self.step
                      + self.w_switch * abs(st - st0))
                hv = h(nx, ny)
                if math.isinf(hv):
                    continue
                nodes[nid] = (nx, ny, nth, ng, i, st)
                heapq.heappush(pq, (ng + hv, nid))
                nid += 1
        return None


def densify(path, ds=0.25, wheelbase=GEM.wheelbase, smooth_m=1.5):
    """Resample a Hybrid-A* rear-axle path (x, y, th, steer) to uniform arc length.
    Heading is interpolated from the planner's own headings and curvature comes
    from its steering (kappa = tan(delta)/L), lightly smoothed — finite-differencing
    the positions would give spiky curvature from the 0.8 m primitives."""
    xy = path[:, :2]
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    s = np.arange(0, seg[-1], ds)
    x = np.interp(s, seg, xy[:, 0])
    y = np.interp(s, seg, xy[:, 1])
    th = np.interp(s, seg, np.unwrap(path[:, 2]))
    # steer of node i applies on the arc (i-1 -> i): assign to arc midpoints
    k_nodes = np.tan(path[:, 3]) / wheelbase
    mids = np.r_[0, (seg[1:] + seg[:-1]) / 2]
    k = np.interp(s, mids, np.r_[k_nodes[1:2] if len(k_nodes) > 1 else [0.0], k_nodes[1:]])
    n = max(1, int(smooth_m / ds))
    k = np.convolve(np.pad(k, n, mode="edge"), np.ones(2 * n + 1) / (2 * n + 1), mode="same")[n:-n]
    return np.stack([x, y, th, k, s], 1)  # x, y, heading, curvature, arc length (rear axle)
