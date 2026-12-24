"""Retiming experiment for the 26 controller. All simulations use the original MuJoCo clock."""

import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np

from .assets import OUTPUTS, PROJECT
from .learning import eligible, episode_batch, reinforce, reward, run_worker, write_json

# Rows are descent, ascent and feed durations in 10 ms control steps.
EXPLORATION = np.array(
    [
        [52, 56, 60, 64, 68, 72, 76, 80],
        [35, 39, 43, 47, 51, 55, 59, 63],
        [170, 173, 176, 179, 182, 185, 188, 191],
    ]
)
CONTACT = np.array(
    [
        [66, 68, 70, 72, 74, 76, 78, 80],
        [36, 40, 44, 48, 50, 52, 55, 58],
        [175, 176, 177, 178, 179, 180, 181, 182],
    ]
)


def retime(reference, ticks):
    down, up, feed = map(int, ticks)
    # ALIGN uses the original 15 ticks. The interval includes the preceding upstroke.
    period = down + up + feed + reference["hold"] + 15
    return dict(reference, down=down, up=up, period_steps=period)


def speed_return(outcome, baseline):
    if not eligible(outcome) or outcome["cuts"] != 9:
        return -6.0
    saved = baseline["seconds"] - outcome["seconds"]
    return float(reward(outcome) + 0.42 * saved)


def search(base, baseline, batch, seed=26, iterations=3, population=8, choices=CONTACT):
    """Only timings are trainable; keep BC feed gains, curve and left-hand geometry."""
    return reinforce(
        batch,
        choices,
        np.zeros_like(choices, dtype=float),
        lambda action: retime(base, action),
        lambda outcome: speed_return(outcome, baseline),
        seed=seed,
        iterations=iterations,
        population=population,
        rate=0.5,
    )


def shortlist(history, baseline):
    # Compare the time/accuracy tradeoff only after verifying all eight beats.
    pool = {}
    for entry in history:
        for trial in entry["trials"]:
            metrics = trial["metrics"]
            if (
                eligible(metrics)
                and metrics["cuts"] == 9
                and metrics["seconds"] < baseline["seconds"]
                and metrics["max_beat_error_s"] <= 0.01
                and metrics["interval_range_s"] <= 0.01
            ):
                pool[json.dumps(trial["policy"], sort_keys=True)] = trial
    return sorted(pool.values(), key=lambda t: speed_return(t["metrics"], baseline), reverse=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--iterations", type=int, default=3)
    parser.add_argument("--population", type=int, default=8)
    parser.add_argument("--seed", type=int, default=26)
    parser.add_argument(
        "--wide", action="store_true", help="Reproduce the wider exploratory timing range"
    )
    args = parser.parse_args()
    if args.workers < 1 or args.population < 2 or args.iterations < 1:
        parser.error("Need positive worker and iteration counts and at least two samples")
    folder = args.output or OUTPUTS / datetime.now().strftime("retime-%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, flush=True)
    base = json.loads((PROJECT / "manifests/cadence26.json").read_text())
    baseline = run_worker(folder / "reference.json", base, True)
    if not eligible(baseline):
        raise RuntimeError(f"Baseline failed: {baseline}")
    choices = EXPLORATION if args.wide else CONTACT
    history = search(
        base,
        baseline,
        episode_batch(folder, args.workers),
        args.seed,
        args.iterations,
        args.population,
        choices,
    )
    write_json(
        folder / "training.json",
        {"iterations": history, "seed": args.seed, "baseline": baseline, "choices": choices.tolist()},
    )
    options = shortlist(history, baseline)
    summary = {"baseline": baseline, "shortlist": options}
    if options:
        candidate = options[0]["policy"]
        rerun = run_worker(folder / "candidate.json", candidate, True)
        summary["validation"] = rerun
        summary["reproduced"] = rerun == options[0]["metrics"]
        if summary["reproduced"]:
            print("Retimed candidate", rerun, flush=True)
    write_json(folder / "summary.json", summary)


if __name__ == "__main__":
    main()
