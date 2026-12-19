"""Export a fine-tuned checkpoint (.pt from finetune.py) to ONNX for the cart.

    python -m gem_drive.export_onnx models/sidewalk_r2.pt            # -> models/sidewalk_r2.onnx

The cart then needs only onnxruntime (TensorRT / CUDA on the Orin, CPU anywhere),
not PyTorch or onnx2torch. The output-slice table is stored in the ONNX metadata,
and the export is checked against the PyTorch model on random inputs before it is
written: it refuses to save a file whose outputs do not match.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np


def export(pt_path, out_path=None, opset=17, check=True):
    import onnx
    import torch

    from . import comma_torch
    from .policy import INPUT_ORDER

    pt_path = Path(pt_path)
    out_path = Path(out_path or pt_path.with_suffix(".onnx"))
    net, sl = comma_torch.load(verify=False)
    sd = torch.load(pt_path, map_location="cpu")
    net.load_state_dict(sd["model"] if "model" in sd else sd)
    net = net.float().eval()

    rng = np.random.default_rng(0)
    ex = dict(
        img=rng.integers(0, 255, (1, 12, 128, 256), dtype=np.uint8),
        big_img=rng.integers(0, 255, (1, 12, 128, 256), dtype=np.uint8),
        features_buffer=rng.normal(0, 1, (1, 24, 512)).astype(np.float32),
        desire_pulse=np.zeros((1, 25, 8), np.float32),
        traffic_convention=np.array([[1, 0]], np.float32),
        action_t=np.array([[0.55, 0.7]], np.float32))
    args = tuple(torch.from_numpy(ex[k]) for k in INPUT_ORDER)
    with torch.no_grad():
        ref = net(*args)[0].numpy()
        torch.onnx.export(net, args, str(out_path), input_names=INPUT_ORDER, output_names=["outputs"],
                          opset_version=opset, do_constant_folding=True, dynamo=False)

    m = onnx.load(str(out_path))
    slices = {k: [v.start, v.stop] for k, v in sl.items()}
    for k, v in (("output_slices_json", json.dumps(slices)), ("source_checkpoint", pt_path.name)):
        p = m.metadata_props.add()
        p.key, p.value = k, v
    onnx.save(m, str(out_path))

    if check:
        import onnxruntime as ort
        sess = ort.InferenceSession(str(out_path), providers=["CPUExecutionProvider"])
        names = [i.name for i in sess.get_inputs()]        # the exporter drops inputs the net never reads
        got = sess.run(None, {k: ex[k] for k in names})[0][0]
        err = float(np.abs(got - ref).max())
        scale = float(np.abs(ref).max())
        corr = float(np.corrcoef(got, ref)[0, 1])
        ok = err <= 0.01 * scale and corr >= 0.9999
        print(f"onnxruntime vs torch: max err {err:.2e} (scale {scale:.1f}), corr {corr:.6f} -> "
              f"{'OK' if ok else 'MISMATCH'}")
        if not ok:
            out_path.unlink()
            raise SystemExit("export does not match the checkpoint; file removed")
    print(f"wrote {out_path} ({out_path.stat().st_size / 1e6:.0f} MB)")
    return out_path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkpoint")
    ap.add_argument("--out")
    ap.add_argument("--opset", type=int, default=17)
    a = ap.parse_args(argv)
    export(a.checkpoint, a.out, a.opset)


if __name__ == "__main__":
    sys.exit(main())
