"""Lightweight kinematic pedestrians that walk on the sidewalk/crosswalk surface.

MetaUrban's own animated humans ship only in its gated full asset pack
(form: https://forms.office.com/r/tFBRFk7u4E). Until that's installed these
stand-ins give the planner/controller real moving people to yield to:

  * wanderers — walk between random points on the legal surface (along/against the cart)
  * crossers  — wait near the cart's route and step across it when the cart is close
                (the dart-out case behavior_velocity_planner's run_out module exists for)

They are rendered as 0.5 x 0.4 x 1.75 m boxes so cameras see them. They do NOT yield
to the cart: worst-case behaviour, the cart must handle it.
"""
import math

import numpy as np


def _grid_path(free, start, goal):
    """Shortest 8-connected path on a boolean grid (scikit-image MCP, C speed)."""
    from skimage.graph import route_through_array
    cost = np.where(free, 1.0, np.inf)
    try:
        path, _ = route_through_array(cost, start[::-1], goal[::-1], fully_connected=True, geometric=True)
    except ValueError:
        return None
    return [(c, r) for r, c in path]


class Ped:
    RADIUS = 0.3

    def __init__(self, kind, waypoints, speed, trigger_s=None):
        self.kind, self.wp, self.speed = kind, waypoints, speed
        self.pos = np.array(waypoints[0], float)
        self.vel = np.zeros(2)
        self.k = 1
        self.trigger_s = trigger_s   # crosser: start when cart's arc-length passes this
        self.active = trigger_s is None
        self.node = None

    def step(self, dt):
        if not self.active or self.k >= len(self.wp):
            self.vel[:] = 0
            return
        tgt = np.asarray(self.wp[self.k])
        d = tgt - self.pos
        n = np.linalg.norm(d)
        if n < 0.2:
            self.k += 1
            return
        self.vel = d / n * self.speed
        self.pos = self.pos + self.vel * dt


class PedestrianSim:
    def __init__(self, cmap, rng, route=None, n_wander=12, n_cross=4):
        self.m, self.rng = cmap, rng
        f = 5  # 0.5 m grid for ped routing
        self.f = f
        from scipy import ndimage
        self.free = ndimage.binary_erosion(cmap.legal[::f, ::f], iterations=1)
        ys, xs = np.nonzero(self.free)
        self.cells = np.stack([xs, ys], 1)
        self.peds = []
        for _ in range(n_wander):
            p = self._wanderer()
            if p:
                self.peds.append(p)
        if route is not None:
            for _ in range(n_cross):
                p = self._crosser(route)
                if p:
                    self.peds.append(p)

    def _cell_to_w(self, c):
        return self.m.g2w(np.asarray(c, float) * self.f)

    def _w_to_cell(self, xy):
        g = (self.m.w2g(xy) / self.f).astype(int)
        return int(g[0]), int(g[1])

    def _wanderer(self):
        for _ in range(10):
            a, b = self.cells[self.rng.integers(len(self.cells), size=2)]
            if np.linalg.norm(a - b) * self.f * self.m.res < 25:
                continue
            path = _grid_path(self.free, tuple(a), tuple(b))
            if path:
                wps = [self._cell_to_w(c) for c in path[::2]] + [self._cell_to_w(path[-1])]
                return Ped("wander", wps, self.rng.uniform(0.9, 1.5))
        return None

    def _crosser(self, route):
        """Pick a point on the route 20 m+ from the start; place a ped 3-5 m to one
        side, walking across to the other side when the cart is ~8-12 m away."""
        if route[-1, 4] < 30:
            return None
        s = self.rng.uniform(20, route[-1, 4] - 8)
        i = int(np.searchsorted(route[:, 4], s))
        x, y, th = route[i, :3]
        nrm = np.array([-math.sin(th), math.cos(th)])
        side = self.rng.choice([-1, 1])
        a = np.array([x, y]) + side * nrm * self.rng.uniform(2.5, 4.0)
        b = np.array([x, y]) - side * nrm * self.rng.uniform(2.5, 4.0)
        if not (self._on_legal(a) and self._on_legal(b)):
            return None
        trig = s - self.rng.uniform(8, 12)
        return Ped("cross", [a, b], self.rng.uniform(1.0, 1.6), trigger_s=trig)

    def _on_legal(self, xy):
        g = self.m.w2g(xy).astype(int)
        return 0 <= g[0] < self.m.W and 0 <= g[1] < self.m.H and self.m.legal[g[1], g[0]]

    def step(self, dt, cart_s, cart_xy=None):
        for p in self.peds:
            if not p.active and p.trigger_s is not None and (
                    cart_s >= p.trigger_s or
                    (cart_xy is not None and np.linalg.norm(np.asarray(cart_xy) - p.wp[0]) < 9.0)):
                # also trigger on proximity: a cart that stopped short (yielding) must not
                # deadlock with a person who only starts walking once it gets closer
                p.active = True
            p.step(dt)
            if p.kind == "wander" and p.k >= len(p.wp):   # respawn a new walk
                q = self._wanderer()
                if q:
                    p.wp, p.k, p.pos, p.speed = q.wp, 1, np.array(q.wp[0], float), q.speed

    def observations(self):
        return [(p.pos.copy(), p.vel.copy(), Ped.RADIUS) for p in self.peds]

    # ---- rendering into the Panda3D scene (so the cameras see them) ----
    def attach(self, engine):
        from metaurban.engine.asset_loader import AssetLoader
        for p in self.peds:
            np_ = engine.worldNP.attachNewNode("ped")
            mdl = engine.loader.loadModel(AssetLoader.file_path("models", "box.bam"))
            mdl.reparentTo(np_)
            mn, mx = mdl.getTightBounds()
            sz = mx - mn
            mdl.setScale(0.5 / max(sz[0], 1e-3), 0.4 / max(sz[1], 1e-3), 1.75 / max(sz[2], 1e-3))
            mdl.setPos(0, 0, 0.875 - (mn[2] + sz[2] / 2) * 1.75 / max(sz[2], 1e-3))
            col = self.rng.uniform(0.2, 0.9, 3)
            # MetaUrban's simplepbr shader reads the material base colour, not vertex colour
            from panda3d.core import Material
            mat = Material()
            mat.setBaseColor((float(col[0]), float(col[1]), float(col[2]), 1.0))
            mat.setRoughness(0.8)
            mdl.setTextureOff(1)
            mdl.setMaterial(mat, 1)
            p.node = np_
        self.sync()

    def sync(self):
        for p in self.peds:
            if p.node is not None:
                p.node.setPos(float(p.pos[0]), float(p.pos[1]), 0.0)
                if np.linalg.norm(p.vel) > 0.05:
                    p.node.setH(math.degrees(math.atan2(p.vel[1], p.vel[0])) - 90)

    def detach(self):
        for p in self.peds:
            if p.node is not None:
                p.node.removeNode()
                p.node = None
