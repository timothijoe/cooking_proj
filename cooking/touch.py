"""Learn fingertip pressure corrections and predict support after a regrasp (MuJoCo only)."""

import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np

from .assets import CUTTING, OUTPUTS
from .coupled import layers, predict, rollout
from .learning import write_json
from .regrasp import FingerTransfer


def supported(loads):
    return (loads > 0.38) & (loads < 0.75)


def features(history):
    """One row per finger, all measurements available at the decision instant."""
    y = np.array(history[-5:])
    if y.shape != (5, 3) or not np.isfinite(y).all():
        raise ValueError("Expected five finite three-finger measurements")
    return np.column_stack(
        (
            (y[-1] - 0.55) * 3,
            (y[-1] - y[-2]) * 10,
            (y[-1] - y.mean(0)) * 6,
            y.std(0) * 10,
            (y[-1] - y[-1].mean()) * 4,
        )
    )


def examples(path, horizon):
    if not 1 <= horizon <= 20:
        raise ValueError("Correction horizon must be between 1 and 20 samples")
    with np.load(path, allow_pickle=False) as d:
        phases, loads = d["phase"], d["loads_n"]
    for start in np.flatnonzero((phases == "RESEAT") & (np.roll(phases, 1) != "RESEAT")):
        ends = np.flatnonzero(~np.isin(phases[start:], ("RESEAT", "SETTLE")))
        if start < 5 or not len(ends) or phases[start + ends[0]] != "HOLD":
            raise ValueError(f"Incomplete reseat trace in {path}")
        stop = start + ends[0]
        for i in range(start - 1, stop - 1):
            if i + 20 >= len(loads):
                break
            # Distill several future expert corrections into one bounded move.
            corrections = np.clip((loads[i : i + horizon] - 0.55) * 0.18, -0.12, 0.12)
            target = np.clip(corrections.sum(0), -0.12, 0.12)
            label = supported(loads[i + 1 : i + 21]).all(axis=0)
            yield features(loads[i - 4 : i + 1]), target, label


def fit(files, horizon=3, seed=29, threshold=0.98):
    import torch

    from .neural import export, network

    torch.manual_seed(seed)
    torch.set_num_threads(1)
    rows = [row for path in files for row in examples(path, horizon)]
    if not rows:
        raise ValueError("No complete reseat windows in the training data")
    x, y, ready = [torch.tensor(np.concatenate(col), dtype=torch.float64) for col in zip(*rows)]
    net = network(5, 2)
    opt = torch.optim.Adam(net.parameters(), lr=0.01)
    for _ in range(700):
        z, logit = net(x).T
        mse = (z.tanh() - y / 0.12).square().mean()
        bce = torch.nn.functional.binary_cross_entropy_with_logits(logit, ready)
        loss = mse * 4 + bce
        opt.zero_grad()
        loss.backward()
        opt.step()
    return {
        "weights": export(net),
        "horizon": horizon,
        "seed": seed,
        "rows": len(x),
        "threshold": threshold,
    }


def infer(model, history):
    pred = np.array([predict(model, row) for row in features(history)])
    if pred.shape != (3, 2) or not np.isfinite(pred).all():
        raise RuntimeError("Invalid force or readiness prediction")
    return 0.00012 * np.tanh(pred[:, 0]), 1 / (1 + np.exp(-np.clip(pred[:, 1], -50, 50)))


class Touch:
    """Use learned corrections only after an unloaded transfer. Audit every early release."""

    def __init__(self, params):
        self.model = layers(params["weights"])
        self.threshold = params["threshold"]
        self.history = []
        self.events = []
        self.pending = 0
        if not 0 < self.threshold <= 1:
            raise ValueError("Readiness threshold must be in (0,1]")

    def observe(self, loads):
        self.history.append(loads.copy())
        self.history = self.history[-5:]
        if self.pending:
            record = self.events[-1]
            record["future"].append(loads.tolist())
            self.pending -= 1
            if not supported(loads).all():
                record["miss"] = True
                raise RuntimeError("Predicted support left the load band during confirmation")

    def reseat(self, task, hold_steps):
        task.phase = "RESEAT"
        event = {
            "step_s": task.r.d.time,
            "entry_n": task.loads.tolist(),
            "force": [],
            "future": [],
            "miss": False,
        }
        self.events.append(event)
        dz, _ = infer(self.model, self.history)
        for i in range(240):
            task.tips[:, 2] += dz
            task.tick()
            next_dz, p = infer(self.model, self.history)
            event["force"].append([*task.loads.tolist(), *(dz * 1e3).tolist(), *p.tolist()])
            dz = next_dz
            yield task.phase
            if supported(task.loads).all():
                task.phase = "SETTLE"
                if p.min() >= self.threshold:
                    break
        else:
            raise RuntimeError("Learned reseat did not confirm three-finger support")
        event.update(ticks=i + 1, probability=p.tolist(), ready_time=task.r.d.time)
        self.pending = 20
        task.phase = "HOLD"
        # Monitor the next 20 actual samples. For cuts 3 and 6 the last 15
        # overlap wrist preparation. At the end, keep holding to finish the audit.
        for _ in range(20 if len(task.r.events) == 9 else hold_steps):
            dz, _ = infer(self.model, self.history)
            task.tips[:, 2] += dz
            task.tick()
            yield task.phase


def training_files(root):
    # Exclude the 28-series reference, its repeated runs, and duplicate exports.
    sources = [
        "m6lite750_anchor22_4.25",
        "m6lite750_anchor22_4",
        "m6lite750_anchor22_5",
        "m6lite750_flow24",
        "learning25/validation-6",
        "learning25/validation-7",
        "fast27a/evaluation",
    ]
    files = [root / s / "rollout.npz" for s in sources]
    files += sorted((root / "learn26pilot").glob("*/rollout.npz"))
    files += sorted((root / "learn27pilot").glob("*/rollout.npz"))
    return files


def configure_timing(policy, overrides):
    """Apply a fixed timing profile to the existing neural controllers."""
    allowed = {
        "period_steps",
        "down",
        "up",
        "hold",
        "ramp_pct",
        "descent_mix_pct",
        "lift_mix_pct",
        "overlap",
        "window",
        "window_step",
        "clearance_steps",
        "transfer_steps",
    }
    if set(overrides) - allowed or any(type(v) is not int for v in overrides.values()):
        raise ValueError("Expected only integer timing parameters")
    return {**policy, **overrides}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--request", type=Path, default=CUTTING / "learning28/sample.json")
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--model", type=Path, help="Load a trained dual-output controller instead of fitting"
    )
    parser.add_argument(
        "--timing", type=Path, help="Optional motion timing JSON, e.g. manifests/tempo30.json"
    )
    parser.add_argument(
        "--finger-transfer", type=Path, help="Optional left-hand-only transfer profile JSON"
    )
    parser.add_argument(
        "--loaded-retreat-ms",
        type=int,
        help="Active wrist travel after cuts 1 and 2 of each group, in 10 ms increments. Preserve the cutting cadence.",
    )
    parser.add_argument(
        "--follow-limit-mm-s",
        type=float,
        help="Maximum forward tracking speed while following the moving guard (default 10 mm/s)",
    )
    parser.add_argument("--seed", type=int, help="Override the frozen PPO rollout seed")
    args = parser.parse_args()
    active = args.loaded_retreat_ms
    if args.follow_limit_mm_s is not None and (not active or not 0 < args.follow_limit_mm_s <= 30):
        parser.error("--follow-limit-mm-s requires --loaded-retreat-ms and a limit in (0, 30]")
    if active is not None and (active <= 0 or active % 10):
        parser.error("--loaded-retreat-ms must be a positive multiple of 10")
    folder = args.output or OUTPUTS / datetime.now().strftime("touch-%Y%m%d-%H%M%S-%f")
    if not args.request.is_file():
        parser.error("Missing PPO request. Supply --request with a recorded 28-series sample.json")
    req = json.loads(args.request.read_text())
    if args.timing:
        req["policy"] = configure_timing(req["policy"], json.loads(args.timing.read_text()))
    if args.model:
        model = json.loads(args.model.read_text())
    else:
        files = training_files(OUTPUTS)
        try:
            model = fit(files)
        except (ModuleNotFoundError, FileNotFoundError) as exc:
            parser.error(
                f"Training requires local expert recordings and PyTorch. Use --model for inference. {exc}"
            )
        model["sources"] = [str(f.relative_to(OUTPUTS)) for f in files]
    profile = (
        FingerTransfer(**json.loads(args.finger_transfer.read_text())) if args.finger_transfer else None
    )
    policy = Touch(model)
    folder.mkdir(parents=True, exist_ok=False)
    write_json(folder / "touch.json", model)
    seed = req.get("seed") if args.seed is None else args.seed
    print(folder, flush=True)
    result = rollout(
        req["policy"],
        seed,
        folder / "evaluation",
        reseat=policy,
        transfer_profile=profile,
        loaded_retreat_steps=None if active is None else active // 10,
        follow_limit_mm_s=args.follow_limit_mm_s,
    )
    result.update(seed=seed)
    write_json(folder / "episode.json", result)
    print(result["metrics"])
    if not result["metrics"]["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
