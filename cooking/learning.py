"""MuJoCo-only imitation and episodic policy search for guard-guided slicing."""

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import numpy as np

from .assets import OUTPUTS
from .cutting.guided import Guided750
from .cutting.run import dual, save
from .scene import TABLE


class CommandLog:
    """Record commands from the original controller, paired with pre-action observations."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.feed_data = []
        self.path_data = []

    def follow_retreat(self):
        edge = self.d.site("edge").xpos[1]
        gap = self.guide_y() - self.blade_y()
        previous = self.y
        super().follow_retreat()
        self.feed_data.append((len(self.events), self.d.time, gap, edge - previous, self.y - previous))

    def advance(self, y, z):
        self.z_command = z
        super().advance(y, z)

    def run(self, cycles=3):
        for phase in super().run(cycles):
            if phase in ("ESTABLISH_SUPPORT", "HOLD"):
                self.retreat_origin = self.task.pos[1]
            if phase in ("SUPPORT_RETREAT", "FEED_GUARD", "CUT_DOWN", "CUT_UP"):
                cut = len(self.events) - int(phase == "CUT_UP")
                value = (
                    self.z_command if phase.startswith("CUT") else self.task.pos[1] - self.retreat_origin
                )
                self.path_data.append((cut, phase, value))
            yield phase


class Demonstrator(CommandLog, Guided750):
    def __init__(self):
        super().__init__(continuous=True)


def demonstrate(folder, teacher=None):
    if teacher is None:
        teacher = Demonstrator()
    report = dual(3, robot=teacher)[-1]
    cuts, phases, commands = zip(*teacher.path_data)
    np.savez_compressed(
        folder / "expert.npz",
        feed=np.asarray(teacher.feed_data),
        cut=cuts,
        phase=phases,
        command_m=commands,
    )
    report["guide"] = teacher.guide_report()
    return report


def clone(path):
    """Fit a bounded affine feed rule and a phase-conditioned cubic motion primitive."""
    with np.load(path, allow_pickle=False) as data:
        cut, phase, z, feed = (data[k] for k in ("cut", "phase", "command_m", "feed"))

    def command(k, channel):
        return z[(cut == k) & (phase == channel)]

    # First two groups for fitting, final group reserved for command reconstruction.
    X = np.column_stack((feed[:, 2:4] * 1e6, np.ones(len(feed))))
    y = feed[:, 4] * 1e6
    training = feed[:, 0] < 6
    # At the two actuator rate limits the underlying linear command is censored.
    inner = training & (y > 1e-6) & (y < 100 - 1e-6)
    coef, _, rank, _ = np.linalg.lstsq(X[inner], y[inner], rcond=None)
    if rank != 3:
        raise ValueError("Insufficient unsaturated feed samples")
    coef = coef.round(10)
    down = np.stack([command(k, "CUT_DOWN") for k in range(6)])
    up = np.stack([command(k, "CUT_UP") for k in range(6)])
    bottom, top = down[:, -1].mean(), up[:, -1].mean()
    n = int(np.flatnonzero(np.abs(down[0] - bottom) < 1e-9)[0] + 1)

    def design(steps):
        u = np.arange(1, steps + 1) / steps
        return np.column_stack((u * u, u * u * u))

    design_matrix = np.vstack((design(n), design(up.shape[1])))
    progress = np.r_[
        (down[:, :n].mean(axis=0) - top) / (bottom - top), (up.mean(axis=0) - bottom) / (top - bottom)
    ]
    shape = np.linalg.lstsq(design_matrix, progress, rcond=None)[0].round(10)
    fractions = [command(k, "FEED_GUARD")[-1] / command(k + 1, "FEED_GUARD")[-1] for k in (1, 4)]
    policy = {
        "feed": coef.tolist(),
        "curve": shape.tolist(),
        "down": n,
        "hold": down.shape[1] - n,
        "up": up.shape[1],
        "extra": round(float(np.mean(fractions)) - 2 / 3, 10),
    }
    prediction = np.clip(X @ coef, 0, 100)
    metrics = {
        "train_cuts": 6,
        "holdout_cuts": 3,
        "train_feed": int(training.sum()),
        "holdout_feed": int((~training).sum()),
        "feed_mae_um": float(np.mean(np.abs(prediction[~training] - y[~training]))),
    }
    # The two held-out feed segments do not enter any fit.
    if metrics["holdout_feed"] == 0 or not np.isfinite(metrics["feed_mae_um"]):
        raise ValueError("Missing test group")
    return policy, metrics


class Student(Guided750):
    minimum_period = 260

    def __init__(self, policy):
        if not all(
            type(policy[key]) is int and 1 <= policy[key] <= 150 for key in ("down", "up", "hold")
        ):
            raise ValueError("Invalid stroke durations")
        curve = np.asarray(policy["curve"])
        feed = np.asarray(policy["feed"])
        if curve.shape != (2,) or feed.shape != (3,) or not np.all(np.isfinite(feed)):
            raise ValueError("Invalid policy dimensions or gains")
        a, b = curve
        if not np.isclose(a + b, 1) or a < 0 or 2 * a + 3 * b < -1e-8:
            raise ValueError("Stroke must be monotone with fixed endpoints")
        if not 0 <= policy["extra"] < 1 / 3:
            raise ValueError("Invalid left retreat schedule")
        self.period_steps = policy.get("period_steps")
        if self.period_steps is not None and (
            type(self.period_steps) is not int or not self.minimum_period <= self.period_steps <= 420
        ):
            raise ValueError("Unsupported target period")
        self.policy = policy
        self.second_segment_extra = policy["extra"]
        super().__init__(continuous=True)
        # Compensate landing compliance without changing the requested slice thickness.
        correction = policy.get("landing_mm", 0.0)
        if not -1 <= correction <= 1:
            raise ValueError("Landing compensation must stay within 1 mm")
        self.task.stride += correction * 0.001

    def segment_steps(self):
        if self.period_steps is None:
            return super().segment_steps()
        # Schedule from measured split time. Late support delays the next cut,
        # never bypassing the tactile gate or accelerating the blade to catch up.
        descent = self.policy["down"] + self.policy["hold"] + 15
        feed = self.period_steps - self.policy["up"] - descent
        if feed < 80:
            raise ValueError("Insufficient time for wrist retreat")
        first = 80
        if self.events:
            elapsed = round((self.d.time - self.events[-1]["time_s"]) * 100)
            first = max(38, self.period_steps - elapsed - descent)
        return first, feed, feed

    def feed_delta(self):
        a, b, c = self.policy["feed"]
        # Evaluate the affine map in world coordinates before subtracting
        # the previous setpoint, keeping the same rounding as the actuator interface.
        face_offset = a * self.blade_y() - b * self.d.site("edge").xpos[1]
        return (a * self.guide_y() - face_offset + c / 1e6) - b * self.y

    def heights(self, descending):
        bottom = TABLE + 0.00015
        start = self.stroke_high if descending else bottom
        # Preserve the arithmetic order used to calibrate the two endpoints.
        travel = bottom - self.stroke_high if descending else self.stroke_high - TABLE - 0.00015
        steps = self.policy["down" if descending else "up"]
        a, b = self.policy["curve"]
        for i in range(1, steps + 1):
            u = i / steps
            yield start + travel * (u * u * (a + b * u))
        if descending:
            for _ in range(self.policy["hold"]):
                yield bottom


def stats(report):
    g = report["guide"]
    err = np.abs(np.array(g["material_steps_mm"]) - g["pitch_mm"])
    intervals = np.diff([e["time_s"] for e in report["events"]])
    if not len(intervals) or len(err) != len(intervals) or np.any(intervals <= 0):
        raise ValueError("Inconsistent cut timing or slice count")
    # The first slice after each hand transfer must be included separately.
    transfer = err[2::3]
    target = report.get("policy", {}).get("period_steps", np.mean(intervals) * 100) / 100
    if report.get("coordination"):
        target = np.array([step["target_s"] for step in report["coordination"][1:]])
        if target.shape != intervals.shape:
            raise ValueError("Expected one scheduling decision per cut")
    return {
        "success": True,
        "transfer_mae_mm": float(transfer.mean()) if len(transfer) else None,
        "intervals_s": intervals.round(5).tolist(),
        "interval_range_s": round(float(np.ptp(intervals)), 5),
        "max_beat_error_s": round(float(np.abs(intervals - target).max()), 5),
        "cuts": len(report["events"]),
        "seconds": report["duration_s"],
        "mae_mm": float(err.mean()),
        "max_error_mm": float(err.max()),
        "contact": g["contact_fraction"],
        "peak_drift_mm": g["peak_tip_drift_mm"],
        "max_reverse_mm": max(m["reverse_mm"] for m in g["feed_moves"]),
    }


def evaluate(policy, cycles=3, folder=None):
    robot = Student(policy)
    try:
        result = dual(cycles, robot=robot)
    except RuntimeError as error:
        return {"success": False, "cuts": len(robot.events), "reason": str(error)}
    report = result[-1]
    report.update(
        guide=robot.guide_report(),
        assembly=robot.metadata(),
        policy=policy,
        duration_s=round(robot.d.time, 3),
    )
    if folder is not None:
        folder.mkdir()
        save(folder, *result)
    return stats(report)


def reward(outcome):
    """Nine-cut return, including both first slices after a finger transfer."""
    if not eligible(outcome) or outcome["cuts"] != 9:
        return -6.0
    accuracy = 5 * outcome["mae_mm"] + 2 * outcome["max_error_mm"] + 2 * outcome["transfer_mae_mm"]
    rhythm = 4 * outcome["max_beat_error_s"] + 2 * outcome["interval_range_s"]
    # Cap the time incentive so precision and cadence dominate.
    speed = np.clip((42 - outcome["seconds"]) / 10, -1, 1)
    return float(np.clip(5 - accuracy - rhythm + speed, -5, 6))


def candidate(bc, action):
    # Keep the demonstrated blade speed. Learn the cutting period and wrist allocation.
    period, offset = action
    return dict(bc, period_steps=int(period), extra=round(float(bc["extra"] + offset), 6))


def improve(bc, batch, seed=26, iterations=3, population=6):
    """REINFORCE on two categorical actions with a full nine-cut return."""
    choices = np.array(
        [[370, 375, 380, 385, 390, 395, 400], [-0.02, -0.015, -0.01, -0.005, 0, 0.005, 0.01]]
    )
    logits = np.zeros_like(choices)
    logits[:, 4] = 1.0
    return reinforce(
        batch,
        choices,
        logits,
        lambda action: candidate(bc, action),
        reward,
        seed=seed,
        iterations=iterations,
        population=population,
        rate=0.35,
    )


def reinforce(batch, choices, logits, propose, score, *, seed, iterations, population, rate):
    """Update a categorical distribution for each action using a shared return."""
    if population < 2 or iterations < 1:
        raise ValueError("REINFORCE requires at least two samples and one iteration")
    rng = np.random.default_rng(seed)
    history = []
    for iteration in range(iterations):
        probs = np.exp(logits - logits.max(axis=1, keepdims=True))
        probs /= probs.sum(axis=1, keepdims=True)
        ids = np.column_stack([rng.choice(len(row), population, p=row) for row in probs])
        proposals = [propose(choices[np.arange(len(choices)), action]) for action in ids]
        outcomes = batch(proposals)
        scores = np.asarray([score(o) for o in outcomes])
        # Leave-one-out baseline excludes each sample's own reward.
        advantage = (scores - scores.mean()) * population / (population - 1)
        gradient = np.eye(choices.shape[1])[ids] - probs
        logits += rate * np.mean(advantage[:, None, None] * gradient, axis=0)
        history.append(
            {
                "iteration": iteration,
                "next_logits": logits.tolist(),
                "probs": probs.tolist(),
                "actions": ids.tolist(),
                "scores": scores.tolist(),
                "trials": [
                    {"policy": p, "metrics": o} for p, o in zip(proposals, outcomes, strict=True)
                ],
            }
        )
    return history


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def run_worker(path, policy, full=False):
    """An MCUT timeout is an infrastructure error, not a bad policy reward."""
    write_json(path, policy)
    cmd = [sys.executable, "-m", "cooking.learning", "--trial", str(path)]
    if full:
        cmd.append("--full")
    for attempt in range(2):
        try:
            with path.with_suffix(".log").open("ab") as log:
                subprocess.run(cmd, check=True, timeout=240, stdout=log, stderr=subprocess.STDOUT)
            return json.loads(path.with_suffix(".result.json").read_text())
        except subprocess.TimeoutExpired:
            if attempt:
                raise


def calibrate_landing(bc, batch):
    """Explicit sweep at the reference beat, separate from policy-gradient samples."""
    reference = candidate(bc, (375, -0.005))
    policies = [{**reference, "landing_mm": mm} for mm in (0.0, 0.2, 0.35, 0.5, 0.65, 0.8, 1.0)]
    outcomes = batch(policies)
    return {
        "method": "landing_calibration",
        "scores": [reward(r) for r in outcomes],
        "trials": [{"policy": p, "metrics": r} for p, r in zip(policies, outcomes, strict=True)],
    }


def episode_batch(folder, workers):
    """Reuse identical deterministic runs while maintaining sampling multiplicity."""
    trials = folder / "trials"
    trials.mkdir()
    cache = {}

    def batch(proposals):
        keys = [json.dumps(p, sort_keys=True) for p in proposals]
        todo = list(dict.fromkeys(k for k in keys if k not in cache))
        paths = [trials / f"{len(cache) + i}.json" for i in range(len(todo))]
        with ThreadPoolExecutor(max_workers=workers) as pool:
            outcomes = list(pool.map(run_worker, paths, map(json.loads, todo)))
        cache.update(zip(todo, outcomes, strict=True))
        print(f"Evaluated {len(cache)} distinct nine-cut episodes", flush=True)
        return [cache[k] for k in keys]

    return batch


def train(folder, bc, workers=4, seed=26, iterations=3):
    batch = episode_batch(folder, workers)
    history = improve(bc, batch, seed=seed, iterations=iterations)
    calibration = calibrate_landing(bc, batch)
    write_json(
        folder / "training.json", {"seed": seed, "iterations": history, "calibration": calibration}
    )
    return [*history, calibration]


def candidates(history, bc):
    """Rank complete proposals by precision, beat regularity and time."""
    results = {}
    for epoch in history:
        for trial in epoch["trials"]:
            p, r = trial["policy"], trial["metrics"]
            if p != bc and eligible(r) and r["cuts"] == 9 and r["interval_range_s"] <= 0.1:
                results[json.dumps(p, sort_keys=True)] = reward(r)
    return [json.loads(k) for k in sorted(results, key=results.get, reverse=True)]


def eligible(outcome):
    return outcome["success"] and outcome["contact"] >= 0.90 and outcome["max_reverse_mm"] <= 0.5


def summarize(bc, reference, policies, outcomes):
    if not eligible(reference) or reference["cuts"] != 9:
        raise RuntimeError("Cloned policy did not meet the nine-cut baseline")
    tested = [{"policy": p, "metrics": r} for p, r in zip(policies, outcomes, strict=True)]
    accepted = [
        row
        for row in tested
        if eligible(row["metrics"])
        and row["metrics"]["cuts"] == 9
        and row["metrics"]["seconds"] < reference["seconds"]
        and row["metrics"]["interval_range_s"] <= min(0.10, reference["interval_range_s"])
        and row["metrics"]["max_beat_error_s"] <= 0.10
        and row["metrics"]["mae_mm"] < reference["mae_mm"]
        and row["metrics"]["max_error_mm"] <= reference["max_error_mm"]
    ]
    best = max(accepted, key=lambda row: reward(row["metrics"]), default=None)
    return {
        "baseline": reference,
        "validation": tested,
        "improved": bool(best),
        "selected": best["policy"] if best else bc,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="New result folder")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--expert", type=Path, help="Reuse a nine-cut expert.npz recorded by this module")
    mode.add_argument(
        "--policy", type=Path, help="Evaluate a saved policy for nine cuts without training"
    )
    mode.add_argument("--trial", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--full", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--seed", type=int, default=26)
    parser.add_argument(
        "--iterations", type=int, default=3, help="Six nine-cut policy samples per iteration"
    )
    args = parser.parse_args()
    if args.trial:
        policy = json.loads(args.trial.read_text())
        outcome = evaluate(policy, 3, args.trial.with_suffix("") if args.full else None)
        write_json(args.trial.with_suffix(".result.json"), outcome)
        return
    if args.iterations < 1 or args.workers < 1:
        parser.error("Use positive iteration and worker counts")
    folder = args.output or OUTPUTS / datetime.now().strftime("learning-%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, flush=True)
    if args.policy:
        score = run_worker(folder / "evaluation.json", json.loads(args.policy.read_text()), True)
        print(score)
        if not score["success"]:
            raise SystemExit(1)
        return
    if not args.expert:
        write_json(folder / "expert.json", demonstrate(folder))
    bc, metrics = clone(args.expert or folder / "expert.npz")
    write_json(folder / "imitation.json", metrics)
    baseline = run_worker(folder / "bc.json", bc, True)
    if not eligible(baseline):
        raise RuntimeError(f"BC verification failed: {baseline}")
    history = train(folder, bc, args.workers, args.seed, args.iterations)
    policies = candidates(history, bc)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        paths = [folder / f"validation-{i}.json" for i in range(len(policies))]
        outcomes = list(pool.map(run_worker, paths, policies, [True] * len(paths)))
    result = summarize(bc, baseline, policies, outcomes)
    write_json(folder / "summary.json", result)
    write_json(folder / "selected.json", result["selected"])
    print(
        "Improved time and accuracy at steady cadence"
        if result["improved"]
        else "Retained behavior clone",
        flush=True,
    )


if __name__ == "__main__":
    main()
