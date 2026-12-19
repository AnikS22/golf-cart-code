"""Camera-only driving policy: comma's model, run exactly the way openpilot's modeld runs it.

Inputs the policy is allowed to see (and nothing else):
  - the narrow + wide front camera frames (comma model frames, camrig.py)
  - ego speed (wheel speed over J1939 / EKF) and the measured steering angle
  - a navigation DESIRE derived from the GPS mission (turn left / right / none), like
    comma's nav: it says which way to go at a fork, never where the path or obstacles are

Buffering copies selfdrive/modeld/compile_modeld.py: the model runs at 20 Hz. `img` is
two frames 0.2 s apart (a 5-deep queue sampled [0, 4]). `features_buffer` is the last
24 hidden states sampled every 4th run (4.8 s of context). `desire_pulse` is a
100-deep queue max-pooled in blocks of 4.

Outputs are converted to an action the way openpilot does (drive_helpers.py):
curvature from the plan's yaw at action_t, accel from the plan's speed at action_t.

Backends (same inputs/outputs, picked from the weights path):
  None          comma's stock driving_supercombo.onnx  (onnxruntime if installed, else torch)
  *.onnx        an exported (fine-tuned) model          -> onnxruntime: TensorRT / CUDA / CPU
  *.pt          a training checkpoint                   -> PyTorch via onnx2torch (dev / sim)
The cart only needs onnxruntime (export a .pt with `python -m gem_drive.export_onnx`).
"""
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

INPUT_ORDER = ["img", "big_img", "features_buffer", "desire_pulse", "traffic_convention", "action_t"]

T_IDXS = np.array([10.0 * (i / 32) ** 2 for i in range(33)])
X_IDXS = np.array([192.0 * (i / 32) ** 2 for i in range(33)])
LEAD_T_IDXS = np.array([0., 2., 4., 6., 8., 10.])
FRAME_SKIP = 4           # 20 Hz runs -> 5 Hz context (openpilot); the sim runs 25 Hz with skip 5
MIN_STABLE_DELAY = 0.3
MIN_SPEED = 1.0          # openpilot clips vego here for curvature-from-yaw

DESIRE = {"none": 0, "turnLeft": 1, "turnRight": 2, "laneChangeLeft": 3, "laneChangeRight": 4,
          "keepLeft": 5, "keepRight": 6}


@dataclass
class PolicyOut:
    plan: np.ndarray           # (33, 15) mean: pos xyz, vel xyz, acc xyz, euler xyz, euler rate xyz
    plan_std: np.ndarray
    edges: np.ndarray          # (2, 33, 2) left/right edge (y, z) at X_IDXS
    edges_std: np.ndarray
    lead: np.ndarray           # (3, 6, 4) x, y, v, a at LEAD_T_IDXS, for 3 time offsets
    lead_prob: np.ndarray      # (3,)
    curvature: float           # 1/m, + = RIGHT (openpilot desiredCurvature convention; verified on sim curves)
    accel: float
    v_target: float
    should_stop: bool


def _sig(x):
    return 1 / (1 + np.exp(-np.clip(x, -30, 30)))


def parse(out, sl):
    """Slice + decode a (2576,) output vector the way parse_model_outputs.py does."""
    def mdn(name, shape):
        raw = out[sl[name]]
        n = raw.shape[0] // 2
        return raw[:n].reshape(shape), np.exp(np.clip(raw[n:2 * n], -np.inf, 11)).reshape(shape)
    plan, plan_std = mdn("plan", (33, 15))
    edges, edges_std = mdn("road_edges", (2, 33, 2))
    lead, _ = mdn("lead", (3, 6, 4))
    return dict(plan=plan, plan_std=plan_std, edges=edges, edges_std=edges_std, lead=lead,
                lead_prob=_sig(out[sl["lead_prob"]]), hidden=out[sl["hidden_state"]])


def action_from_plan(plan, v_ego, lat_t, long_t):
    """openpilot drive_helpers.get_curvature_from_plan / get_accel_from_plan."""
    yaws, yaw_rates = plan[:, 11], plan[:, 14]
    if lat_t < MIN_STABLE_DELAY:
        psi = (lat_t / MIN_STABLE_DELAY) * np.interp(MIN_STABLE_DELAY, T_IDXS, yaws)
    else:
        psi = np.interp(lat_t, T_IDXS, yaws)
    v = max(v_ego, MIN_SPEED)
    curv = 2 * psi / (v * lat_t) - yaw_rates[0] / v
    speeds, accels = plan[:, 3], plan[:, 6]
    v_now, a_now = speeds[0], accels[0]
    if long_t < MIN_STABLE_DELAY:
        v_tgt = v_now + (long_t / MIN_STABLE_DELAY) * (np.interp(MIN_STABLE_DELAY, T_IDXS, speeds) - v_now)
    else:
        v_tgt = np.interp(long_t, T_IDXS, speeds)
    a_tgt = 2 * (v_tgt - v_now) / long_t - a_now
    return float(curv), float(a_tgt), float(v_tgt), bool(v_now < 0.3 and a_tgt < 0.1)


def output_slices_from_onnx(path):
    import onnx
    m = onnx.load(str(path), load_external_data=False)
    meta = {p.key: p.value for p in m.metadata_props}
    return _slices_from_meta(meta)


def _slices_from_meta(meta):
    import codecs
    import pickle
    if "output_slices_json" in meta:                     # written by export_onnx.py
        return {k: slice(*v) for k, v in json.loads(meta["output_slices_json"]).items()}
    return pickle.loads(codecs.decode(meta["output_slices"].encode(), "base64"))


class OnnxBackend:
    def __init__(self, path, providers=None):
        import onnxruntime as ort
        avail = ort.get_available_providers()
        want = providers or ["TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider"]
        prov = [p for p in want if p in avail]
        opts = ort.SessionOptions()
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.sess = ort.InferenceSession(str(path), opts, providers=prov)
        self.sl = _slices_from_meta(self.sess.get_modelmeta().custom_metadata_map)
        self.types = {i.name: i.type for i in self.sess.get_inputs()}
        self.provider = self.sess.get_providers()[0]

    def __call__(self, inp):
        feed = {}
        for k in self.types:                              # exported nets may drop unused inputs
            x = inp[k]
            t = self.types[k]
            feed[k] = x.astype(np.float16) if "float16" in t else x.astype(np.float32) if "float)" in t else x
        return self.sess.run(None, feed)[0][0].astype(np.float32)


class TorchBackend:
    def __init__(self, weights=None, device=None):
        import torch
        from . import comma_torch
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else
                                 "mps" if torch.backends.mps.is_available() else "cpu")
        self.net, self.sl = comma_torch.load(verify=weights is None)
        if weights:
            sd = torch.load(weights, map_location="cpu")
            self.net.load_state_dict(sd["model"] if "model" in sd else sd)
        self.net = self.net.to(self.device).eval()
        self.provider = f"torch:{self.device}"

    def __call__(self, inp):
        with self.torch.no_grad():
            t = [self.torch.from_numpy(inp[k]).to(self.device) for k in INPUT_ORDER]
            return self.net(*t)[0].float().cpu().numpy()


def make_backend(weights=None, device=None):
    if weights is not None and str(weights).endswith(".onnx"):
        return OnnxBackend(weights)
    if weights is None:
        from .comma_torch import ONNX_PATH
        try:
            import onnxruntime  # noqa: F401
            if device is None:
                return OnnxBackend(ONNX_PATH)
        except ImportError:
            pass
    return TorchBackend(weights, device)


class CommaPolicy:
    """Stateful runner around a (possibly fine-tuned) supercombo, buffered like modeld."""

    def __init__(self, weights=None, device=None, lat_delay=0.35, long_delay=0.5, frame_skip=FRAME_SKIP, hz=20.0,
                 backend=None):
        self.backend = backend or make_backend(weights, device)
        self.sl = self.backend.sl
        self.name = ("comma stock (road)" if weights is None else f"fine-tuned: {Path(weights).name}") + \
            f" [{self.backend.provider}]"
        # the column's measured response (~0.3 s) + frame/action delay, as modeld computes action_t
        self.fs = frame_skip
        self.lat_t = lat_delay + 1.5 / hz
        self.long_t = long_delay + 1.5 / hz
        self.reset()

    def reset(self):
        self.img_q = np.zeros((self.fs + 1, 6, 128, 256), np.uint8)
        self.big_q = np.zeros_like(self.img_q)
        self.feat_q = np.zeros((self.fs * 24, 512), np.float32)
        self.des_q = np.zeros((self.fs * 25, 8), np.float32)
        self.prev_feat = np.zeros(512, np.float32)
        self.prev_desire = np.zeros(8, np.float32)
        self.n = 0

    def inputs(self, yuv_narrow, yuv_wide, desire="none"):
        """Push one 20 Hz frame; return the model input dict (numpy, batch 1)."""
        if self.n == 0:                                   # fill history with the first frame
            self.img_q[:] = yuv_narrow
            self.big_q[:] = yuv_wide
        self.img_q = np.roll(self.img_q, -1, 0); self.img_q[-1] = yuv_narrow
        self.big_q = np.roll(self.big_q, -1, 0); self.big_q[-1] = yuv_wide
        d = np.zeros(8, np.float32)
        if DESIRE.get(desire, 0):
            d[DESIRE[desire]] = 1
        pulse = np.where(d - self.prev_desire > 0.99, d, 0)    # rising edge only, like modeld
        pulse[0] = 0
        self.prev_desire = d
        self.des_q = np.roll(self.des_q, -1, 0); self.des_q[-1] = pulse
        self.feat_q = np.roll(self.feat_q, -1, 0); self.feat_q[-1] = self.prev_feat
        self.n += 1
        return dict(
            img=self.img_q[::self.fs].reshape(1, 12, 128, 256),
            big_img=self.big_q[::self.fs].reshape(1, 12, 128, 256),
            features_buffer=self.feat_q[::self.fs][None],
            desire_pulse=self.des_q.reshape(25, self.fs, 8).max(1)[None],
            traffic_convention=np.array([[1, 0]], np.float32),
            action_t=np.array([[self.lat_t, self.long_t]], np.float32))

    def step(self, yuv_narrow, yuv_wide, v_ego, desire="none"):
        inp = self.inputs(yuv_narrow, yuv_wide, desire)
        out = self.backend(inp)
        p = parse(out, self.sl)
        self.prev_feat = p["hidden"].astype(np.float32)
        curv, acc, v_tgt, stop = action_from_plan(p["plan"], v_ego, self.lat_t, self.long_t)
        return PolicyOut(p["plan"], p["plan_std"], p["edges"], p["edges_std"], p["lead"], p["lead_prob"],
                         curv, acc, v_tgt, stop)
