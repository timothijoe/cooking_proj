"""Train residual timing and feed corrections on full MuJoCo episodes."""

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

from .assets import OUTPUTS, PROJECT
from .learning import CommandLog, Student, demonstrate, eligible, reward, write_json


class Expert27(CommandLog, Student):
    """Record the pre-action feedback and commands from the retimed teacher."""


def worker(path):
    for attempt in range(2):
        try:
            with path.with_suffix(".log").open("ab") as log:
                subprocess.run(
                    [sys.executable, "-m", "cooking.coupled", str(path)],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    check=True,
                    timeout=150,
                )
            return json.loads(path.with_suffix(".result.json").read_text())
        except subprocess.TimeoutExpired:
            if attempt:
                raise


def train(root, base, rounds=4, batch=10, seed=28, workers=6):
    from .neural import PPO, export

    model = PPO(seed)
    history = []
    for epoch in range(rounds):
        folder = root / f"round{epoch}"
        folder.mkdir()
        policy = {**base, "actor": export(model.actor)}
        paths = []
        for i in range(batch):
            path = folder / f"{i}.json"
            write_json(path, {"policy": policy, "seed": seed * 1000 + epoch * batch + i, "save": True})
            paths.append(path)
        with ThreadPoolExecutor(max_workers=workers) as pool:
            episodes = list(pool.map(worker, paths))
        stats = model.update(episodes)
        stats.update(epoch=epoch, complete=sum(ep["metrics"]["success"] for ep in episodes))
        history.append(stats)
        print(stats, flush=True)
        write_json(folder / "updated.json", {**base, "actor": export(model.actor)})
        write_json(root / "history.json", history)
        write_json(folder / "critic.json", export(model.critic))
    return history


def select_episode(root):
    """Identify a reproducible sampled episode from an updated actor, not a deployment policy."""
    qualified = []
    for path in sorted(root.glob("round*/*.result.json")):
        if path.parent.name == "round0":
            continue
        metrics = json.loads(path.read_text())["metrics"]
        if (
            eligible(metrics)
            and metrics["cuts"] == 9
            and metrics["max_beat_error_s"] <= 0.01
            and metrics["interval_range_s"] <= 0.01
            and metrics["seconds"] < 33.37
        ):
            qualified.append((reward(metrics), path))
    if not qualified:
        return None
    _, path = max(qualified)
    request = path.with_name(path.name.replace(".result.json", ".json"))
    write_json(root / "sample.json", json.loads(request.read_text()))
    return str(request.relative_to(root))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--expert", type=Path, help="Existing expert.npz from 27")
    parser.add_argument("--rounds", type=int, default=4)
    parser.add_argument("--batch", type=int, default=10)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--seed", type=int, default=28)
    parser.add_argument(
        "--period-steps", type=int, default=299, choices=range(280, 321), metavar="280..320"
    )
    parser.add_argument("--window", type=int, default=86, choices=range(45, 111), metavar="45..110")
    args = parser.parse_args()
    if args.rounds < 1 or args.batch < 2 or args.workers < 1:
        parser.error("Need at least one round, two episodes and one worker")
    try:
        from .neural import imitate
    except ModuleNotFoundError as exc:
        parser.error(f"Install the optional PyTorch training dependencies: {exc}")
    root = args.output or OUTPUTS / datetime.now().strftime("ppo-%Y%m%d-%H%M%S-%f")
    root.mkdir(parents=True, exist_ok=False)
    print(root, flush=True)
    policy = json.loads((PROJECT / "manifests/retime27.json").read_text())
    if not args.expert:
        write_json(root / "expert.json", demonstrate(root, Expert27(policy)))
    nets, errors = imitate(args.expert or root / "expert.npz")
    write_json(root / "bc.json", nets)
    write_json(root / "imitation.json", errors)
    policy.update(nets, overlap=4, window=args.window, period_steps=args.period_steps)
    train(root, policy, args.rounds, args.batch, args.seed, args.workers)
    print("Sample passing the screening checks:", select_episode(root))


if __name__ == "__main__":
    main()
