"""Camera calibration file for gem_drive.cart.

1) Intrinsics from a checkerboard (print one: 9x6 inner corners, 25 mm squares, on
   something flat). Capture 20-40 views across the whole image at different tilts:

    python -m gem_drive.calibrate capture --camera /dev/video0 --out calib_imgs/   # SPACE saves, q quits
    python -m gem_drive.calibrate intrinsics calib_imgs/ --board 9x6 --square 0.025 -o front_cam.json

   (or, before a checkerboard is at hand: `pinhole --width 1920 --height 1080 --hfov 73 -o front_cam.json`)

2) Mount angles. Park on level ground facing down a long straight sidewalk and run
   `gem_drive.cart --shadow`. In runs/<run>/dash.mp4 the magenta line is where the
   horizon must sit. Edit pitch_deg (true horizon BELOW the line -> decrease it, above -> increase) / roll_deg,
   and yaw_deg until the sidewalk's vanishing point is centred, then re-check.

3) `check` prints how much of each comma model frame the camera covers.
"""
import argparse
import glob
import math
from pathlib import Path

import cv2
import numpy as np

from .camera import CameraCalib, OneCamera


def capture(a):
    from .hwio import Camera
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    cam = Camera(a.camera, a.width, a.height)
    n = len(list(out.glob("*.png")))
    while True:
        f, _, _ = cam.latest()
        if f is None:
            cv2.waitKey(30)
            continue
        cv2.imshow("calib (SPACE save, q quit)", cv2.resize(f, (960, int(960 * f.shape[0] / f.shape[1]))))
        k = cv2.waitKey(30) & 0xFF
        if k == ord(" "):
            cv2.imwrite(str(out / f"{n:03d}.png"), f)
            n += 1
            print("saved", n)
        elif k == ord("q"):
            break
    cam.close()


def intrinsics(a):
    cols, rows = (int(x) for x in a.board.lower().split("x"))
    obj = np.zeros((rows * cols, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square
    objs, imgs, size = [], [], None
    for p in sorted(glob.glob(str(Path(a.folder) / "*.png")) + sorted(glob.glob(str(Path(a.folder) / "*.jpg")))):
        g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        size = g.shape[::-1]
        ok, c = cv2.findChessboardCorners(g, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
            objs.append(obj)
            imgs.append(c)
    print(f"board found in {len(objs)} images")
    if len(objs) < 10:
        raise SystemExit("need >= 10 good views")
    if a.fisheye:
        K, D = np.zeros((3, 3)), np.zeros((4, 1))
        rms, K, D, _, _ = cv2.fisheye.calibrate([o[:, None] for o in objs], imgs, size, K, D,
                                                flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW)
    else:
        rms, K, D, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None)
    print(f"RMS reprojection error {rms:.3f} px (good: < 0.5)")
    c = CameraCalib(size[0], size[1], K.tolist(), D.ravel().tolist(), fisheye=a.fisheye)
    c.save(a.out)
    hf = math.degrees(2 * math.atan(size[0] / 2 / K[0, 0]))
    print(f"wrote {a.out}: f = {K[0, 0]:.0f} px, HFOV ~{hf:.0f} deg")
    check_calib(c)


def check_calib(c):
    cover, notes = OneCamera(c).coverage()
    print("model-frame coverage:", {k: f"{v * 100:.1f}%" for k, v in cover.items()})
    for n in notes:
        print("  !", n)
    if not notes:
        print("  ok: one camera fills both comma frames")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("capture")
    p.add_argument("--camera", default="/dev/video0")
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--height", type=int, default=1080)
    p.add_argument("--out", required=True)
    p = sp.add_parser("intrinsics")
    p.add_argument("folder")
    p.add_argument("--board", default="9x6")
    p.add_argument("--square", type=float, default=0.025)
    p.add_argument("--fisheye", action="store_true")
    p.add_argument("-o", "--out", required=True)
    p = sp.add_parser("pinhole")
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--height", type=int, default=1080)
    p.add_argument("--hfov", type=float, required=True)
    p.add_argument("--pitch", type=float, default=0.0)
    p.add_argument("-o", "--out", required=True)
    p = sp.add_parser("check")
    p.add_argument("calib")
    a = ap.parse_args(argv)
    if a.cmd == "capture":
        capture(a)
    elif a.cmd == "intrinsics":
        intrinsics(a)
    elif a.cmd == "pinhole":
        c = CameraCalib.pinhole(a.width, a.height, a.hfov, pitch_deg=a.pitch)
        c.save(a.out)
        check_calib(c)
    else:
        check_calib(CameraCalib.load(a.calib))


if __name__ == "__main__":
    main()
