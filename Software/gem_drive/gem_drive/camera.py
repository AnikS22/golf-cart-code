"""One physical front camera -> both of comma's model frames.

openpilot never feeds raw images to the model. It warps the camera into fixed
"model frames" (common/transformations/model.py) whose optical axis is level with
the road and points straight ahead (the calib frame):

  img      (narrow) 512x256, f = 910 px, principal point (256, 47.6)   HFOV 31 deg
  big_img  (wide)   512x256, f = 455 px, principal point (256, 151.8)  HFOV 59 deg

A comma device fills them from two cameras. Both frames share one centre of
projection, so ONE camera that covers the wide frame's field of view can fill both:
the mapping from a camera pixel to a model-frame pixel is a pure rotation plus
intrinsics (exact, no depth involved), applied here with cv2.remap through the lens
distortion model. The sim rendered both frames from one mount point, so the trained
model never relied on a second camera's viewpoint.

What the camera has to cover (camera looking level, straight ahead):
  horizontal  +-29.4 deg (wide frame)
  vertical    18.4 deg above the horizon, 12.9 deg below it
  resolution  narrow frame needs ~910 px focal length for full detail; less is
              upsampled (softer far field), more is filtered down.
Arducam IMX477 USB3 at 1920x1080 with a ~4 mm low-distortion lens is ~73 x 45 deg,
f ~ 1290 px: covers both frames with margin for mount pitch/yaw. `coverage()` checks
a calibration and says what is missing.

Mount: windshield top centre, 1.50 m above the ground (the height the model was
trained at, cart_parameters.md WINDSHIELD_Z_M). The calibration file holds the
camera's actual pitch / yaw / roll relative to the cart's level forward axis.
"""
import json
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

W, H = 512, 256
FRAMES = {               # name: (focal px, cy px)
    "narrow": (910.0, 47.6),
    "wide": (455.0, 151.8),
}


def bgr_to_yuv6(bgr):
    """(256,512,3) BGR -> openpilot 6-plane YUV420 (6,128,256), exactly compile_modeld's layout."""
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420)
    Y = i420[:H]
    U = i420[H:H + H // 4].reshape(H // 2, W // 2)
    V = i420[H + H // 4:H + H // 2].reshape(H // 2, W // 2)
    return np.stack([Y[0::2, 0::2], Y[1::2, 0::2], Y[0::2, 1::2], Y[1::2, 1::2], U, V], 0)


def project_calib(pts_xyz, name):
    """Points in comma's calib frame (x fwd, y right, z down; origin at the camera) -> pixels."""
    f, cy = FRAMES[name]
    p = np.asarray(pts_xyz, np.float64)
    x = np.maximum(p[:, 0], 1e-3)
    return np.c_[W / 2 + f * p[:, 1] / x, cy + f * p[:, 2] / x], p[:, 0] > 0.5


def _rot(pitch, yaw, roll):
    """Calib-frame direction -> camera (OpenCV: x right, y down, z forward) direction.
    pitch + = camera tilted DOWN, yaw + = camera turned RIGHT, roll + = clockwise as
    seen from behind the camera."""
    # calib (x fwd, y right, z down) -> level camera axes (x right, y down, z fwd)
    base = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy_, sy = math.cos(yaw), math.sin(yaw)
    cr, sr = math.cos(roll), math.sin(roll)
    # camera rotated by yaw about its y (down) axis, pitch about x (right), roll about z
    Ry = np.array([[cy_, 0, -sy], [0, 1, 0], [sy, 0, cy_]])
    Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    Rz = np.array([[cr, sr, 0], [-sr, cr, 0], [0, 0, 1]])
    return Rz @ Rx @ Ry @ base


@dataclass
class CameraCalib:
    width: int
    height: int
    K: list                               # 3x3 intrinsics (px)
    dist: list = field(default_factory=lambda: [0, 0, 0, 0, 0])   # OpenCV k1 k2 p1 p2 k3
    fisheye: bool = False                 # True: dist = [k1 k2 k3 k4] (cv2.fisheye)
    pitch_deg: float = 0.0                # + = tilted down
    yaw_deg: float = 0.0                  # + = turned right
    roll_deg: float = 0.0
    height_m: float = 1.50                # above the ground, for reference/HUD

    @staticmethod
    def load(path):
        d = json.loads(open(path).read())
        return CameraCalib(**{k: v for k, v in d.items() if k in CameraCalib.__dataclass_fields__})

    def save(self, path):
        open(path, "w").write(json.dumps(self.__dict__, indent=1))

    @staticmethod
    def pinhole(width, height, hfov_deg, **kw):
        f = width / 2 / math.tan(math.radians(hfov_deg) / 2)
        return CameraCalib(width, height, [[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], **kw)


class OneCamera:
    """Precomputed remaps: physical frame (BGR) -> {'narrow','wide'} model frames."""

    def __init__(self, calib: CameraCalib):
        self.calib = calib
        K = np.array(calib.K, float)
        R = _rot(math.radians(calib.pitch_deg), math.radians(calib.yaw_deg), math.radians(calib.roll_deg))
        self.maps, self.levels, self.cover = {}, {}, {}
        f_cam = float(K[0, 0])
        for name, (f, cy) in FRAMES.items():
            # filter before sampling: halve the source (pyrDown) while it is still >= 2x finer
            lev = 0
            while f_cam / (2 ** (lev + 1)) >= f * 1.0 and lev < 4:
                lev += 1
            s = 1.0 / 2 ** lev
            Ks = K.copy()
            Ks[:2] *= s
            Ks[0, 2] = (K[0, 2] + 0.5) * s - 0.5
            Ks[1, 2] = (K[1, 2] + 0.5) * s - 0.5
            u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
            rays = np.stack([np.ones_like(u), (u - W / 2) / f, (v - cy) / f], -1).reshape(-1, 3)
            cam = rays @ R.T
            pts = cam.reshape(-1, 1, 3)
            if calib.fisheye:
                img, _ = cv2.fisheye.projectPoints(pts, np.zeros(3), np.zeros(3), Ks,
                                                   np.array(calib.dist[:4], float))
            else:
                img, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), Ks, np.array(calib.dist, float))
            img = img.reshape(H, W, 2).astype(np.float32)
            behind = (cam[:, 2] <= 0.05).reshape(H, W)
            img[behind] = -1
            ws, hs = calib.width * s, calib.height * s
            inside = (img[..., 0] >= 0) & (img[..., 0] <= ws - 1) & (img[..., 1] >= 0) & (img[..., 1] <= hs - 1)
            self.maps[name] = (img[..., 0].copy(), img[..., 1].copy())
            self.levels[name] = lev
            self.cover[name] = float(inside.mean())
        self.f_cam = f_cam

    def coverage(self):
        """Fraction of each model frame the camera actually sees, plus notes."""
        notes = []
        for name, c in self.cover.items():
            if c < 0.995:
                notes.append(f"{name} frame only {c * 100:.1f}% covered: wider lens, or fix pitch/yaw")
        if self.f_cam < FRAMES["narrow"][0] * 0.7:
            notes.append(f"camera focal {self.f_cam:.0f} px < 0.7 x narrow frame's 910 px: far field will be "
                         f"soft (upsampled {FRAMES['narrow'][0] / self.f_cam:.1f}x)")
        return dict(self.cover), notes

    def warp(self, bgr):
        """BGR camera frame -> {'narrow': (256,512,3), 'wide': (256,512,3)} BGR."""
        if bgr.shape[1] != self.calib.width or bgr.shape[0] != self.calib.height:
            raise ValueError(f"frame {bgr.shape[1]}x{bgr.shape[0]} != calibration "
                             f"{self.calib.width}x{self.calib.height}")
        pyr = [bgr]
        out = {}
        for name, (mx, my) in self.maps.items():
            while len(pyr) <= self.levels[name]:
                pyr.append(cv2.pyrDown(pyr[-1]))
            out[name] = cv2.remap(pyr[self.levels[name]], mx, my, cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
        return out

    def yuv(self, bgr):
        """BGR camera frame -> (yuv_narrow, yuv_wide, warped BGR dict) for the policy."""
        w = self.warp(bgr)
        return bgr_to_yuv6(w["narrow"]), bgr_to_yuv6(w["wide"]), w
