#!/usr/bin/env python3
"""Fine-tune comma's driving model for sidewalks (Mac GPU / MPS, or CUDA on an HPC node).

  .venv/bin/python -m gemsys.finetune --data data/gemsys/r0 --out models/sidewalk_r1.pt
  .venv/bin/python -m gemsys.finetune --data data/gemsys/r0,data/gemsys/r1 \\
        --init models/sidewalk_r1.pt --out models/sidewalk_r2.pt          # DAgger round 2

Starts from comma's weights (comma_torch.py) and trains the WHOLE network on
camera frames -> teacher targets, with the losses comma's heads were built for
(Laplace NLL = mean + learned uncertainty, BCE for probabilities):

  plan        x, y, forward speed, yaw, accel over 10 s          (drives the cart)
  road_edges  left/right edge of the cart-legal surface          (where the sidewalk is)
  lead        nearest pedestrian in the corridor, x / y / speed  (who to yield to)
  lead_prob   someone in the corridor now / in 2 s / in 4 s

The recurrent context (features_buffer = the model's own last 24 hidden states)
is recomputed with the current weights before each epoch by running every
episode forward in time, as at inference.
"""
import argparse
import json
import math
import random
import time
from pathlib import Path

import numpy as np
import torch

from . import comma_torch

PLAN_W = dict(x=1.0, y=4.0, vx=1.0, yaw=4.0, ax=0.2)


class Episodes:
    def __init__(self, roots):
        self.eps = []
        for root in roots:
            for d in sorted(Path(root).glob("**/labels.npz")):
                d = d.parent
                L = dict(np.load(d / "labels.npz"))
                if len(L["plan"]) < 30:
                    continue
                self.eps.append(dict(dir=str(d), N=np.load(d / "narrow.npy", mmap_mode="r"),
                                     W=np.load(d / "wide.npy", mmap_mode="r"), L=L, n=len(L["plan"]),
                                     H=np.zeros((len(L["plan"]), 512), np.float32)))
        # desire pulses (rising edge, like modeld), then the 25-step window per frame
        for e in self.eps:
            d = e["L"]["desire"].astype(int)
            pulse = np.zeros((e["n"], 8), np.float32)
            for t in range(e["n"]):
                if d[t] != 0 and (t == 0 or d[t - 1] != d[t]):
                    pulse[t, d[t]] = 1
            e["pulse"] = pulse

    def __len__(self):
        return sum(e["n"] for e in self.eps)

    def inputs(self, e, t, action_t, aug=None):
        t0 = max(t - 1, 0)
        img = np.concatenate([e["N"][t0], e["N"][t]], 0)
        big = np.concatenate([e["W"][t0], e["W"][t]], 0)
        if aug is not None:                                  # exposure jitter on the Y planes
            g, b = aug
            img = img.astype(np.float32); big = big.astype(np.float32)
            for a in (img, big):
                a[[0, 1, 2, 3, 6, 7, 8, 9]] = a[[0, 1, 2, 3, 6, 7, 8, 9]] * g + b
            img = np.clip(img, 0, 255).astype(np.uint8); big = np.clip(big, 0, 255).astype(np.uint8)
        feats = np.zeros((24, 512), np.float32)
        lo = max(0, t - 24)
        feats[24 - (t - lo):] = e["H"][lo:t]
        des = np.zeros((25, 8), np.float32)
        lo = max(0, t - 24)
        des[25 - (t + 1 - lo):] = e["pulse"][lo:t + 1]
        return img, big, feats, des, np.array([1, 0], np.float32), np.array(action_t, np.float32)


def batch_tensors(rows, dev):
    cols = list(zip(*rows))
    return [torch.from_numpy(np.stack(c)).to(dev) for c in cols]


@torch.no_grad()
def refresh_hidden(net, sl, data, dev, action_t, bs=48):
    """Run every episode forward in time so features_buffer = the model's own history."""
    net.eval()
    hs = sl["hidden_state"]
    T = max(e["n"] for e in data.eps)
    for t in range(T):
        live = [e for e in data.eps if e["n"] > t]
        for i in range(0, len(live), bs):
            chunk = live[i:i + bs]
            ins = batch_tensors([data.inputs(e, t, action_t) for e in chunk], dev)
            out = net(*ins)[:, hs].float().cpu().numpy()
            for e, h in zip(chunk, out):
                e["H"][t] = h


def laplace(mu, log_std, y, w=None, mask=None):
    log_std = log_std.clamp(min=-5.0, max=8.0)
    nll = (y - mu).abs() * torch.exp(-log_std) + log_std
    if w is not None:
        nll = nll * w
    if mask is not None:
        return (nll * mask).sum() / mask.sum().clamp(min=1.0)
    return nll.mean()


def losses(out, sl, tgt, dev):
    B = out.shape[0]
    plan = out[:, sl["plan"]]
    mu, ls = plan[:, :495].reshape(B, 33, 15), plan[:, 495:990].reshape(B, 33, 15)
    cols = torch.tensor([0, 1, 3, 11, 6], device=dev)
    w = torch.tensor([PLAN_W["x"], PLAN_W["y"], PLAN_W["vx"], PLAN_W["yaw"], PLAN_W["ax"]], device=dev)
    l_plan = laplace(mu[:, :, cols], ls[:, :, cols], tgt["plan"][:, :, cols], w)

    ed = out[:, sl["road_edges"]]
    emu, els = ed[:, :132].reshape(B, 2, 33, 2), ed[:, 132:264].reshape(B, 2, 33, 2)
    l_edge = laplace(emu[..., 0], els[..., 0], tgt["edges"][..., 0], mask=tgt["edge_mask"])

    ld = out[:, sl["lead"]]
    lmu, lls = ld[:, :72].reshape(B, 3, 6, 4), ld[:, 72:144].reshape(B, 3, 6, 4)
    has = (tgt["lead_prob"][:, 0] > 0.5).float()[:, None, None].expand(B, 6, 3)
    l_lead = laplace(lmu[:, 0, :, :3], lls[:, 0, :, :3], tgt["lead"][:, :, :3], mask=has)
    l_lprob = torch.nn.functional.binary_cross_entropy_with_logits(out[:, sl["lead_prob"]], tgt["lead_prob"])
    total = l_plan + 0.5 * l_edge + 0.3 * l_lead + 1.0 * l_lprob
    return total, dict(plan=l_plan.item(), edge=l_edge.item(), lead=l_lead.item(), lprob=l_lprob.item())


@torch.no_grad()
def evaluate(net, sl, data, dev, action_t, max_n=1500):
    net.eval()
    idx = [(e, t) for e in data.eps for t in range(1, e["n"])]
    random.Random(0).shuffle(idx)
    idx = idx[:max_n]
    errs = {1.0: [], 2.0: [], 4.0: []}
    lp_ok, edge_err = [], []
    T = np.array([10.0 * (i / 32) ** 2 for i in range(33)])
    for i in range(0, len(idx), 32):
        ch = idx[i:i + 32]
        out = net(*batch_tensors([data.inputs(e, t, action_t) for e, t in ch], dev)).float().cpu().numpy()
        for (e, t), o in zip(ch, out):
            mu = o[sl["plan"]][:495].reshape(33, 15)
            y = e["L"]["plan"][t]
            for h in errs:
                j = int(np.argmin(np.abs(T - h)))
                errs[h].append(float(np.hypot(*(mu[j, :2] - y[j, :2]))))
            lp = 1 / (1 + np.exp(-o[sl["lead_prob"]][0]))
            lp_ok.append((lp > 0.5) == (e["L"]["lead_prob"][t, 0] > 0.5))
            em = e["L"]["edge_mask"][t]
            if em.any():
                emu = o[sl["road_edges"]][:132].reshape(2, 33, 2)[..., 0]
                edge_err.append(float(np.abs(emu[em] - e["L"]["edges"][t][..., 0][em]).mean()))
    return {f"ade_{h:.0f}s_m": round(float(np.mean(v)), 3) for h, v in errs.items()} | dict(
        lead_acc=round(float(np.mean(lp_ok)), 3), edge_mae_m=round(float(np.mean(edge_err)), 3) if edge_err else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="comma-separated dataset roots")
    ap.add_argument("--init", default=None, help="start from these weights instead of stock comma")
    ap.add_argument("--out", default="models/sidewalk_r1.pt")
    ap.add_argument("--epochs", type=int, default=3)
    ap.add_argument("--bs", type=int, default=16)
    ap.add_argument("--lr", type=float, default=3e-5)
    ap.add_argument("--val-frac", type=float, default=0.1)
    ap.add_argument("--action-t", type=float, nargs=2, default=(0.65, 0.8))
    ap.add_argument("--max-steps", type=int, default=0, help="stop each epoch after N steps (dry runs)")
    args = ap.parse_args()
    dev = "cuda" if torch.cuda.is_available() else "mps" if torch.backends.mps.is_available() else "cpu"
    torch.manual_seed(0)
    net, sl = comma_torch.load(verify=args.init is None)
    if args.init:
        net.load_state_dict(torch.load(args.init, map_location="cpu")["model"])
    net = net.to(dev)
    data = Episodes(args.data.split(","))
    random.Random(1).shuffle(data.eps)
    n_val = max(1, int(len(data.eps) * args.val_frac))
    val = Episodes([]); val.eps = data.eps[:n_val]
    train = Episodes([]); train.eps = data.eps[n_val:]
    print(f"device {dev}: {len(train.eps)} train episodes / {len(train)} frames, {len(val.eps)} val episodes", flush=True)
    at = list(args.action_t)
    refresh_hidden(net, sl, val, dev, at)
    base = evaluate(net, sl, val, dev, at)
    print("stock comma on sidewalk val:", json.dumps(base), flush=True)
    opt = torch.optim.AdamW(net.parameters(), lr=args.lr, weight_decay=1e-4)
    steps_total = args.epochs * (len(train) // args.bs)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=args.lr, total_steps=max(steps_total, 1), pct_start=0.05)
    rng = np.random.default_rng(0)
    hist = [dict(epoch=0, **base)]
    for ep in range(args.epochs):
        t0 = time.time()
        refresh_hidden(net, sl, train, dev, at)
        net.train()
        # keep 1 in 4 of the frames where the cart stands still and is told to keep standing
        idx = [(e, t) for e in train.eps for t in range(1, e["n"])
               if not (e["L"]["v_ego"][t] < 0.1 and e["L"]["plan"][t][:, 3].max() < 0.2) or rng.random() < 0.25]
        random.shuffle(idx)
        run = {}
        for i in range(0, len(idx) - args.bs + 1, args.bs):
            ch = idx[i:i + args.bs]
            rows = [train.inputs(e, t, at, aug=(rng.uniform(0.75, 1.25), rng.uniform(-20, 20))) for e, t in ch]
            ins = batch_tensors(rows, dev)
            tgt = {k: torch.from_numpy(np.stack([e["L"][k][t] for e, t in ch]).astype(np.float32)).to(dev)
                   for k in ("plan", "edges", "edge_mask", "lead", "lead_prob")}
            out = net(*ins)
            loss, parts = losses(out, sl, tgt, dev)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            sched.step()
            for k, v in parts.items():
                run[k] = 0.98 * run.get(k, v) + 0.02 * v
            step = i // args.bs
            if args.max_steps and step >= args.max_steps:
                break
            if step % 100 == 0:
                print(f"ep {ep} step {step}/{len(idx) // args.bs} " + " ".join(f"{k}={v:.3f}" for k, v in run.items())
                      + f"  {(time.time() - t0) / max(step, 1):.2f}s/step", flush=True)
        refresh_hidden(net, sl, val, dev, at)
        m = evaluate(net, sl, val, dev, at)
        hist.append(dict(epoch=ep + 1, **m))
        print(f"epoch {ep + 1} val: {json.dumps(m)}  ({(time.time() - t0) / 60:.1f} min)", flush=True)
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        torch.save(dict(model=net.state_dict(), history=hist, data=args.data, init=args.init or "comma stock"),
                   args.out)
    print("saved", args.out)


if __name__ == "__main__":
    main()
