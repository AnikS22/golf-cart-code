"""comma's driving model (supercombo.onnx, MIT) as a trainable PyTorch module.

onnx2torch stops at ~opset 17. supercombo is opset 20, so four op versions need a
shim: Cast-19 (same as Cast-13), Gelu-20 (tanh approx), and ReduceMean/ReduceL2-18
(axes moved from an attribute to a constant input). `load()` checks the converted
network against onnxruntime before returning it, so a bad shim cannot pass silently.

Input/output layout is openpilot's (see the model's own `output_slices` metadata):
  img, big_img        uint8 (B, 12, 128, 256)  two frames x 6 YUV planes, narrow / wide cam
  features_buffer     (B, 24, 512)  last 24 hidden_state outputs (the temporal context)
  desire_pulse        (B, 25, 8)    nav intent one-hot history (lane change / turn left / right ...)
  traffic_convention  (B, 2)        [1,0] = right-hand traffic
  action_t            (B, 2)        last action (desired curvature, accel)
  -> outputs (B, 2576): plan 33x15 mean+std, lane lines, road edges, lead, hidden_state, ...
"""
import codecs
import pickle
from pathlib import Path

import numpy as np
import onnx
import onnx.numpy_helper
import warnings

import torch
from onnx2torch import convert
from onnx2torch.node_converters.registry import _CONVERTER_REGISTRY, OperationDescription, add_converter
from onnx2torch.utils.common import OnnxMapping, OperationConverterResult

import os
# comma's stock driving_supercombo.onnx (not in git: 61 MB). Override with GEM_COMMA_ONNX.
ONNX_PATH = Path(os.environ.get("GEM_COMMA_ONNX") or Path(__file__).resolve().parents[3] / "Sim" / "openpilot_sim"
                 / "models" / "driving_supercombo.onnx")
INPUT_ORDER = ["img", "big_img", "features_buffer", "desire_pulse", "traffic_convention", "action_t"]


def _register_shims():
    key = lambda op, v: OperationDescription(domain="", operation_type=op, version=v)
    if key("Gelu", 20) in _CONVERTER_REGISTRY:
        return
    _CONVERTER_REGISTRY[key("Cast", 19)] = _CONVERTER_REGISTRY[key("Cast", 13)]

    class _Gelu(torch.nn.Module):
        def __init__(self, approximate):
            super().__init__()
            self.approximate = approximate

        def forward(self, x):
            return torch.nn.functional.gelu(x, approximate=self.approximate)

    @add_converter(operation_type="Gelu", version=20)
    def _gelu(node, graph):
        return OperationConverterResult(torch_module=_Gelu(node.attributes.get("approximate", "none")),
                                        onnx_mapping=OnnxMapping(inputs=(node.input_values[0],),
                                                                 outputs=node.output_values))

    class _Reduce(torch.nn.Module):
        def __init__(self, kind, axes, keepdims):
            super().__init__()
            self.kind, self.axes, self.keepdims = kind, axes, keepdims

        def forward(self, x):
            if self.kind == "mean":
                return x.mean(dim=self.axes, keepdim=self.keepdims)
            return torch.sqrt((x * x).sum(dim=self.axes, keepdim=self.keepdims))

    def _reduce(kind):
        def conv(node, graph):
            axes = tuple(int(a) for a in graph.initializers[node.input_values[1]].to_torch().reshape(-1).tolist())
            return OperationConverterResult(
                torch_module=_Reduce(kind, axes, bool(node.attributes.get("keepdims", 1))),
                onnx_mapping=OnnxMapping(inputs=(node.input_values[0],), outputs=node.output_values))
        return conv

    add_converter(operation_type="ReduceMean", version=18)(_reduce("mean"))
    add_converter(operation_type="ReduceL2", version=18)(_reduce("l2"))


def output_slices(path=ONNX_PATH):
    m = onnx.load(str(path), load_external_data=False)
    meta = {p.key: p.value for p in m.metadata_props}
    return pickle.loads(codecs.decode(meta["output_slices"].encode(), "base64"))


def load(path=ONNX_PATH, verify=True):
    """Return (torch_module float32, slices). Raises if it does not match onnxruntime."""
    _register_shims()
    model = onnx.load(str(path))
    # Any other op whose newer version only adds types/attrs we don't use (e.g. Reshape-19
    # = Reshape-14 + float8 types): reuse the newest converter onnx2torch has.
    # allowzero=1 only changes Reshape when the target shape holds a 0; check, then drop it
    inits = {i.name: onnx.numpy_helper.to_array(i) for i in model.graph.initializer}
    for n in model.graph.node:
        if n.op_type == "Reshape":
            for a in n.attribute:
                if a.name == "allowzero" and a.i == 1:
                    shp = inits.get(n.input[1])
                    if shp is None or (shp == 0).any():
                        raise NotImplementedError(f"Reshape {n.name}: allowzero with a 0 / dynamic shape")
                    a.i = 0
    # exported at batch 1: make constant Reshape targets batch-agnostic ([1, ...] -> [-1, ...])
    out_shape = {vi.name: [d.dim_value for d in vi.type.tensor_type.shape.dim]
                 for vi in onnx.shape_inference.infer_shapes(model).graph.value_info}
    for n in model.graph.node:
        if n.op_type == "Reshape" and n.input[1] in inits:
            shp = inits[n.input[1]]
            if shp.ndim == 1 and len(shp) > 1 and shp[0] == 1:
                new = shp.copy()
                if (shp == -1).any():          # [1, -1] = flatten per sample: use the static size
                    new[shp == -1] = out_shape[n.output[0]][list(shp).index(-1)]
                new[0] = -1
                for i in model.graph.initializer:
                    if i.name == n.input[1]:
                        i.CopyFrom(onnx.numpy_helper.from_array(new.astype(shp.dtype), i.name))
    # constant (1, k) tensors concatenated onto batch tensors (the 2-wide output pad):
    # broadcast them to the batch with Shape -> Slice -> Concat -> Expand
    nodes = list(model.graph.node)
    for idx in range(len(nodes) - 1, -1, -1):
        n = nodes[idx]
        if n.op_type != "Concat":
            continue
        for j, name in enumerate(n.input):
            arr = inits.get(name)
            if arr is None or arr.ndim != 2 or arr.shape[0] != 1:
                continue
            ref = next(x for x in n.input if x not in inits)
            pre = f"{name}_bcast{idx}"
            for nm, val in ((pre + "_s0", [0]), (pre + "_s1", [1]), (pre + "_k", [arr.shape[1]])):
                model.graph.initializer.append(onnx.numpy_helper.from_array(np.array(val, np.int64), nm))
            new = [onnx.helper.make_node("Shape", [ref], [pre + "_shape"]),
                   onnx.helper.make_node("Slice", [pre + "_shape", pre + "_s0", pre + "_s1"], [pre + "_b"]),
                   onnx.helper.make_node("Concat", [pre + "_b", pre + "_k"], [pre + "_tgt"], axis=0),
                   onnx.helper.make_node("Expand", [name, pre + "_tgt"], [pre])]
            n.input[j] = pre
            for k, nn in enumerate(new):
                model.graph.node.insert(idx + k, nn)
            idx += len(new)
    opset = max(o.version for o in model.opset_import if o.domain in ("", "ai.onnx"))
    for n in model.graph.node:
        v = onnx.defs.get_schema(n.op_type, opset).since_version
        k = OperationDescription(domain="", operation_type=n.op_type, version=v)
        if k not in _CONVERTER_REGISTRY:
            older = sorted(d.version for d in _CONVERTER_REGISTRY if d.operation_type == n.op_type and d.version < v)
            if not older:
                raise NotImplementedError(f"no converter for {n.op_type}-{v}")
            _CONVERTER_REGISTRY[k] = _CONVERTER_REGISTRY[OperationDescription("", n.op_type, older[-1])]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        tm = convert(model).float().eval()
    if verify:
        import onnxruntime as ort
        rng = np.random.default_rng(0)
        inp = dict(img=rng.integers(0, 255, (1, 12, 128, 256), dtype=np.uint8),
                   big_img=rng.integers(0, 255, (1, 12, 128, 256), dtype=np.uint8),
                   features_buffer=(rng.standard_normal((1, 24, 512)) * 0.3).astype(np.float16),
                   desire_pulse=np.zeros((1, 25, 8), np.float16),
                   traffic_convention=np.array([[1, 0]], np.float16), action_t=np.zeros((1, 2), np.float16))
        ref = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"]).run(None, inp)[0]
        with torch.no_grad():
            out = tm(*[torch.from_numpy(inp[k]) if inp[k].dtype == np.uint8 else torch.from_numpy(inp[k]).float()
                       for k in INPUT_ORDER]).numpy()
        # onnxruntime returns fp16, so allow fp16 rounding (~1e-3 of scale) and nothing more
        ref = ref.astype(np.float32)
        err = float(np.abs(out - ref).max())
        corr = float(np.corrcoef(out.ravel(), ref.ravel())[0, 1])
        if err > 0.01 * float(np.abs(ref).max()) or corr < 0.9999:
            raise RuntimeError(f"converted supercombo differs from onnxruntime: max {err}, corr {corr}")
    return tm, output_slices(path)


if __name__ == "__main__":
    import time
    tm, sl = load()
    print("converted + verified;", sum(p.numel() for p in tm.parameters()) / 1e6, "M params")
    print({k: (v.start, v.stop) for k, v in sl.items()})
