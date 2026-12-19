"""Draw comma-format plan / edges / lead onto model-frame images (for labels or predictions)."""
import cv2
import numpy as np

from . import camera as camrig
from .spec import GEM
from .policy import X_IDXS


def yuv6_to_bgr(y6):
    H, W = 256, 512
    Y = np.zeros((H, W), np.uint8)
    Y[0::2, 0::2], Y[1::2, 0::2], Y[0::2, 1::2], Y[1::2, 1::2] = y6[0], y6[1], y6[2], y6[3]
    i420 = np.concatenate([Y, y6[4].reshape(-1, W), y6[5].reshape(-1, W)], 0)
    return cv2.cvtColor(i420, cv2.COLOR_YUV2BGR_I420)


def draw(img, cam, plan=None, edges=None, edge_mask=None, lead=None, lead_prob=None, color=(0, 160, 255),
         thick=2, cam_h=GEM.cam_z):
    img = img.copy()
    if plan is not None:
        pts = np.c_[plan[:, 0], plan[:, 1], np.full(33, cam_h)]
        for side in (-0.7, 0.7):                       # cart-width band
            q = pts.copy(); q[:, 1] += side
            uv, ok = camrig.project_calib(q, cam)
            uv = uv[ok].astype(np.int32)
            if len(uv) > 1:
                cv2.polylines(img, [uv], False, color, thick, cv2.LINE_AA)
    if edges is not None:
        for side in range(2):
            m = edge_mask[side] if edge_mask is not None else np.ones(33, bool)
            q = np.c_[X_IDXS[m], edges[side, m, 0], np.full(m.sum(), cam_h)]
            uv, ok = camrig.project_calib(q, cam)
            uv = uv[ok].astype(np.int32)
            if len(uv) > 1:
                cv2.polylines(img, [uv], False, (60, 230, 60), thick, cv2.LINE_AA)
    if lead is not None and lead.ndim == 3:            # model output (3 time offsets, 6, 4) -> now
        lead = lead[0]
    if lead is not None and lead_prob is not None and lead_prob[0] > 0.5:
        x, y = lead[0, 0], lead[0, 1]
        q = np.array([[x, y - 0.3, cam_h], [x, y + 0.3, cam_h - 1.75]])
        uv, ok = camrig.project_calib(q, cam)
        if ok.all():
            cv2.rectangle(img, tuple(uv[0].astype(int)), tuple(uv[1].astype(int)), (255, 230, 0), thick)
    return img
