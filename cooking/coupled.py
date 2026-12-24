"""Simulate neural lift and feed, including a guarded overlap above the stock."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .cutting.run import dual, save
from .learning import Student, stats, write_json
from .scene import TABLE


def layers(weights):
    return [(np.asarray(w), np.asarray(b)) for w, b in weights]


def predict(model, x):
    for i, (w, b) in enumerate(model):
        x = w @ x + b
        if i + 1 < len(model):
            x = np.tanh(x)
    return x


def blend_progress(u, learned, ramp, mix):
    """Blend learned progress with the integral of a trapezoidal velocity profile."""
    t = min(u, 1 - u)
    distance = (t * t / (2 * ramp) if t < ramp else t - ramp / 2) / (1 - ramp)
    progress = distance if u < 0.5 else 1 - distance
    return learned + mix * (progress - learned)


class Coupled(Student):
    def __init__(self, policy, seed=None):
        self.actor = layers(policy["actor"]) if policy.get("actor") else None
        self.rng = np.random.default_rng(seed) if seed is not None else None
        self.steps = []
        self.curve = layers(policy["curve_net"])
        self.feed = layers(policy["feed_net"])
        self.overlap = policy.get("overlap", 0)
        self.i = 0
        self.tail = 0.0
        self.residual = 0.0
        self.window = policy.get("window", 60)
        self.clearance_steps = policy.get("clearance_steps", 25)
        self.transfer_steps = policy.get("transfer_steps", 50)
        self.window_step = policy.get("window_step", 15)
        if not (
            15 <= self.clearance_steps <= 25
            and 20 <= self.transfer_steps <= 50
            and 1 <= self.window_step <= 15
        ):
            raise ValueError("Invalid clearance, transfer or residual window timing")
        accelerated = any(k in policy for k in ("descent_mix_pct", "lift_mix_pct", "ramp_pct"))
        if accelerated:
            if not (0 < policy.get("ramp_pct", 0) <= 50 and 0 < policy.get("descent_mix_pct", 0) <= 100):
                raise ValueError("Specify a ramp of 1–50% and descent mix of 1–100%")
            if not 0 <= policy.get("lift_mix_pct", 0) <= 100:
                raise ValueError("Invalid lift blend")
            # Reserve the original 80 feed ticks and all 15 alignment ticks.
            self.minimum_period = policy["down"] + policy["hold"] + policy["up"] + 15 + 80
        elif self.transfer_steps < 50:
            self.minimum_period = 210
        if not 0 <= self.overlap < policy["up"] or self.window <= 2 * self.window_step:
            raise ValueError("Invalid overlap or feed window")
        self.history = []
        super().__init__(policy)
        if self.actor:
            # First action sets the cadence residual once for this episode.
            action = self.choose([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            self.period_steps = policy["period_steps"] + 5 * action
        if accelerated and self.period_steps is not None:
            self.period_steps = max(self.period_steps, self.minimum_period)
        elif self.period_steps is None or self.period_steps < 200:
            raise ValueError("Coupled policy needs a bounded period")

    def segment_steps(self):
        first, second, third = super().segment_steps()
        if (
            self.overlap
            and self.policy.get("window", 60) + 2 * self.window_step > min(second, third) + self.overlap
        ):
            raise ValueError("Lift window would extend beyond the feed")
        # Give back the truncated upstroke ticks to the horizontal feed.
        return first, second + self.overlap, third + self.overlap

    def progress(self, u):
        if u >= 1:
            return 1.0
        if u <= 0:
            return 0.0
        return np.clip(predict(self.curve, np.array([2 * u - 1]))[0], 0.0, 1.0)

    def lift_progress(self, u):
        # Continue the same profile through the lift tail during horizontal feed.
        value = self.progress(u)
        mix = self.policy.get("lift_mix_pct", 0) * 0.01
        if not mix:
            return value
        return blend_progress(u, value, self.policy["ramp_pct"] * 0.01, mix)

    def heights(self, descending):
        bottom = TABLE + 0.00015
        if descending:
            mix = self.policy.get("descent_mix_pct", 0) * 0.01
            if mix:
                # Match the calibrated 0.15 mm board offset in millimetres.
                bottom = (TABLE * 1000 + 0.15) / 1000
                ramp = self.policy["ramp_pct"] * 0.01
            for i in range(1, self.policy["down"] + 1):
                u = i / self.policy["down"]
                progress = self.progress(u)
                if mix:
                    progress = blend_progress(u, progress, ramp, mix)
                yield self.stroke_high + (bottom - self.stroke_high) * progress
            for _ in range(self.policy["hold"]):
                yield bottom
            return
        self.i = 0
        self.tail = 0.0
        self.feed_floor = self.stroke_high - 0.001
        up = self.policy["up"]
        overlap = self.overlap if len(self.events) % 3 else 0
        for i in range(1, up - overlap + 1):
            yield bottom + (self.stroke_high - bottom) * self.lift_progress(i / up)
        if overlap:
            # Validate the raised blade before a feed command can be issued.
            self.feed_floor = max(TABLE + 0.053, self.world().vertices[:, 2].max() + 0.001)
            self.tail = overlap / up
            self.decide()

    def choose(self, obs):
        logits = predict(self.actor, np.asarray(obs))
        logp = logits - np.logaddexp.reduce(logits)
        index = int(
            self.rng.choice(len(logp), p=np.exp(logp)) if self.rng is not None else logits.argmax()
        )
        self.steps.append(
            {
                "obs": obs,
                "action": index,
                "logp": float(logp[index]),
                "cuts": len(self.events),
                "reward": 0.0,
            }
        )
        return index - 2

    def decide(self):
        if self.actor:
            # The policy sees only current proprioception and guard feedback.
            obs = [
                0.0,
                (len(self.events) - 4) / 4,
                1.0 if len(self.events) % 3 == 1 else -1.0,
                self.peak_drift * 1000,
                (self.guide_y() - self.blade_y()) * 1000,
                *np.clip((self.task.loads - 0.55) * 5, -1, 1).tolist(),
            ]
            a = self.choose(obs)
            self.window = self.policy["window"] + a * self.window_step
            self.residual = a * 2e-6
        else:
            self.residual = 0.0
        self.events[-1]["lift_window_steps"] = self.window

    def separate(self):
        super().separate()
        if self.steps:
            event = self.events[-1]
            score = 0.55 - 1.6 * max(0.0, 0.95 - event["contact_fraction"])
            if len(self.events) > 1:
                prev = self.events[-2]
                error = abs(event["material_y_mm"] - prev["material_y_mm"] - self.pitch * 1000)
                timing = abs(event["time_s"] - prev["time_s"] - self.period_steps * 0.01)
                score -= (0.9 if len(self.events) % 3 == 1 else 0.65) * error + 2 * timing
            self.steps[-1]["reward"] += float(score)

    def feed_height(self):
        self.i += 1
        if self.i >= self.window or not self.tail:
            return self.stroke_high
        bottom = TABLE + 0.00015
        return bottom + (self.stroke_high - bottom) * self.lift_progress(
            1 - self.tail * (1 - self.i / self.window)
        )

    def feed_delta(self):
        x = np.array([self.guide_y() - self.blade_y(), self.d.site("edge").xpos[1] - self.y]) * 1e4
        return predict(self.feed, x)[0] * 1e-4 + self.residual

    def sample_feed(self):
        if self.tail:
            self.feed_floor = max(self.feed_floor, self.world().vertices[:, 2].max() + 0.001)
        super().sample_feed()
        if self.tail:
            self.history.append(
                [
                    self.d.time,
                    len(self.events),
                    self.d.site("edge").xpos[2],
                    self.feed_floor,
                    self.guide_y(),
                    self.d.site("edge").xpos[1],
                ]
            )


def rollout(
    policy,
    seed=None,
    folder=None,
    *,
    reseat=None,
    transfer_profile=None,
    loaded_retreat_steps=None,
    follow_limit_mm_s=None,
):
    if follow_limit_mm_s is not None and (
        loaded_retreat_steps is None or not 0 < follow_limit_mm_s <= 30
    ):
        raise ValueError("Set a loaded retreat and a follow limit in (0, 30] mm/s")
    r = Coupled(policy, seed)
    if follow_limit_mm_s is not None:
        r.follow_limit_mm_s = follow_limit_mm_s
    r.task.reseat_policy = reseat
    r.task.transfer_profile = transfer_profile
    r.loaded_retreat_steps = loaded_retreat_steps
    try:
        result = dual(3, robot=r)
    except RuntimeError as e:
        metrics = {
            "success": False,
            "reason": str(e),
            "cuts": len(r.events),
            "seconds": round(r.d.time, 2),
        }
        if r.steps:
            r.steps[-1]["reward"] -= 4.0
    else:
        report = result[-1]
        report.update(
            guide=r.guide_report(),
            assembly=r.metadata(),
            duration_s=round(r.d.time, 3),
            policy={**policy, "period_steps": r.period_steps},
            decisions=r.steps,
        )
        metrics = stats(report)
        if r.steps:
            r.steps[-1]["reward"] += float(
                3.0
                + 0.5 * (33.37 - metrics["seconds"])
                - 4 * metrics["mae_mm"]
                - 2 * metrics["max_error_mm"]
                - 4 * metrics["max_beat_error_s"]
                - 10 * max(0.95 - metrics["contact"], 0.0)
            )
            if metrics["contact"] < 0.90 or metrics["max_reverse_mm"] > 0.5:
                r.steps[-1]["reward"] -= 6.0
        if reseat is not None:
            report["reseat"] = reseat.events
        if loaded_retreat_steps is not None:
            report["loaded_retreat_steps"] = loaded_retreat_steps
            report["follow_limit_mm_s"] = r.follow_limit_mm_s
        if transfer_profile is not None:
            report["finger_transfer"] = asdict(transfer_profile)
        if folder is not None:
            folder.mkdir()
            save(folder, *result)
            np.savez_compressed(folder / "overlap.npz", trace=r.history)
    result = {"metrics": metrics, "steps": r.steps, "period_steps": r.period_steps}
    if reseat is not None:
        result["reseat"] = reseat.events
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("request", type=Path, help="JSON policy and optional stochastic rollout seed")
    parser.add_argument("--output", type=Path, help="New output directory for a full nine-cut run")
    parser.add_argument("--greedy", action="store_true", help="Choose the highest-probability residuals")
    args = parser.parse_args()
    request = json.loads(args.request.read_text())
    if args.output:
        args.output.mkdir(parents=True, exist_ok=False)
        path = args.output / "episode.json"
        record = args.output / "evaluation"
    else:
        path = args.request.with_suffix(".result.json")
        record = args.request.with_suffix("") if request.get("save") else None
        if path.exists():
            parser.error("Result already exists. Use --output for a fresh evaluation")
    seed = None if args.greedy else request.get("seed")
    episode = rollout(request["policy"], seed, record)
    write_json(path, episode)
    if args.output:
        print(episode["metrics"])
        if not episode["metrics"]["success"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
