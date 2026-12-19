"""Front camera rig rendered directly in comma's virtual model frames.

openpilot never feeds raw camera images to the model: it warps both cameras into
fixed, calibrated "model frames" (common/transformations/model.py):

  img      (narrow road cam) 512x256, f = 910 px, principal point (256, 47.6)   HFOV 31 deg
  big_img  (wide road cam)   512x256, f = 455 px, principal point (256, 151.8)  HFOV 59 deg

The optical axis is level with the road (calib frame), so the horizon sits at row
47.6 / 151.8. Rendering the sim cameras straight into these frames is what a
perfect calibration + warp produces on the real cart. It keeps comma's pretrained
weights meaningful, and the real cameras are later warped into the same frames.

Consequence to know: with the cart's windshield camera at 1.50 m, the ground first
appears 6.5 m ahead in both frames. Anything closer is below the image, as on a
comma device. Near-field obstacles are the lidar/bumper safety layer's job.
"""
import cv2
import numpy as np

from gemsw.cart import GEM

from gem_drive.camera import FRAMES, H, W, bgr_to_yuv6, project_calib  # noqa: F401  (shared with the cart)
# The agent's origin node is the chassis centre, measured 0.42 m above the surface the
# wheels rest on (settled: origin z 0.57, sidewalk z 0.15). cart_parameters.xacro puts
# the windshield camera 1.50 m above base_link = GROUND, so mount 1.50 - 0.42 above origin.
ORIGIN_ABOVE_GROUND = 0.42
CAM_HEIGHT = GEM.cam_z


# Optional: ONE physical camera (gem_drive.camera.CameraCalib, pinhole only — Panda cannot
# render lens distortion), rendered as sensor "phys" from the same mount. The cart's
# OneCamera warp then makes the model frames from it, exactly as on the Jetson.
PHYS = None


def sensors_cfg():
    from metaurban.component.sensors.rgb_camera import RGBCamera
    d = {k: (RGBCamera, W, H) for k in FRAMES}
    if PHYS is not None:
        d["phys"] = (RGBCamera, PHYS.width, PHYS.height)
    return d


def mount(env):
    """Point both cameras forward from the windshield mount with comma's intrinsics."""
    for name, (f, cy) in FRAMES.items():
        cam = env.engine.get_sensor(name)
        lens = cam.get_lens()
        lens.setFilmSize(W, H)
        lens.setFocalLength(f)
        # Panda film offset is in film units with +y up; the image centre is
        # (H/2 - cy) px below the optical axis
        lens.setFilmOffset(0, -(H / 2 - cy))
        cam.track(env.agent.origin, [0.0, GEM.cam_x, GEM.cam_z - ORIGIN_ABOVE_GROUND], [0, 0, 0])
    if PHYS is not None:
        assert PHYS.roll_deg == 0 and not any(PHYS.dist), "sim physical camera: pinhole, no roll"
        cam = env.engine.get_sensor("phys")
        lens = cam.get_lens()
        (fx, _, cx), (_, fy, cy), _ = PHYS.K
        lens.setFilmSize(PHYS.width, PHYS.height)
        lens.setFocalLength(fx)
        lens.setFilmOffset(cx - PHYS.width / 2, -(cy - PHYS.height / 2))
        # Panda HPR: H + = turn left, P + = nose up. Calib: yaw + = right, pitch + = down.
        cam.track(env.agent.origin, [0.0, GEM.cam_x, GEM.cam_z - ORIGIN_ABOVE_GROUND],
                  [-PHYS.yaw_deg, -PHYS.pitch_deg, 0])


def grab_rgb(env, name):
    img = env.engine.get_sensor(name).perceive(False)       # BGR uint8
    return np.ascontiguousarray(img[..., :3].astype(np.uint8))
