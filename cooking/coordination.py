"""PPO timing decisions between measured cuts in the 750 simulation."""

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

from .assets import OUTPUTS, PROJECT
from .coupled import Coupled, layers, predict
from .cutting.guided import HOVER
from .cutting.run import dual, save
from .learning import stats, write_json
from .regrasp import FingerTransfer
from .touch import Touch, configure_timing


@dataclass(frozen=True)
class Timing:
    period: int = 186
    down: int = 54
    up: int = 20
    height_mm: float = 58
    wrist: int = 36
    fingers: int = 14
    shift: int = 0
    window_delta: int = 0


# Discrete, bounded alternatives. The first decision in a group sets the
# loaded retreats and eventual transfer for the whole three-cut anchor.
ACTIONS = (
    Timing(),
    Timing(183),
    Timing(180, 52, 19),
    Timing(182, 53, 20, 57.5, 35, 13, -2, -2),
    Timing(184, 54, 19, 58, 34, 14, 2, 2),
    Timing(181, 53, 19, 58, 35, 13, 0, -2),
    Timing(185, 53, 20, 58.5, 37, 15, 0, 2),
)
INPUTS = 10


def read(path):
    return json.loads(path.read_text())


def baseline():
    req = read(OUTPUTS / "learning28/sample.json")
    return {
        "policy": configure_timing(req["policy"], read(PROJECT / "manifests/tempo34.json")),
        "seed": req["seed"],
        "touch": read(OUTPUTS / "learned29/touch.json"),
        "profile": read(PROJECT / "manifests/hand31.json"),
        "actions": [asdict(a) for a in ACTIONS],
    }


def slice_score(event, err, interval, last):
    score = 1 - 0.85 * abs(err) - 3 * max(0, 0.95 - event["contact_fraction"])
    score -= 0.2 * max(0, event["peak_descent_force_n"] - 2.5)
    if interval is not None:
        score += 6 * (1.86 - interval)
        if last is not None:
            score -= 4 * abs(interval - last)
    return float(score)


class Adaptive(Coupled):
    def __init__(self, cfg, seed):
        if cfg["actions"] != [asdict(a) for a in ACTIONS]:
            raise ValueError("Incompatible timing actions")
        super().__init__(cfg["policy"].copy(), cfg["seed"])
        self.task.reseat_policy = Touch(cfg["touch"])
        self.profile = FingerTransfer(**cfg["profile"])
        self.follow_limit_mm_s = 18.5
        self.scheduler = layers(cfg["scheduler"]) if cfg.get("scheduler") else None
        self.sampler = np.random.default_rng(seed) if seed is not None else None
        self.plan = []
        self.interval = None
        self.error = 0.0

    def next_cut(self):
        n = len(self.events)
        obs = [
            n / 4 - 1,
            n % 3 - 1,
            float(n % 3 == 0),
            self.error,
            ((self.interval or 1.86) - 1.86) * 10,
            self.peak_drift * 1000,
            self.events[-1]["contact_fraction"] if n else 0,
            *np.clip((self.task.loads - 0.55) * 5, -1, 1).tolist(),
        ]
        index, logp = 0, 0.0
        if self.scheduler:
            logits = predict(self.scheduler, np.asarray(obs))
            probs = logits - np.logaddexp.reduce(logits)
            index = int(
                self.sampler.choice(len(probs), p=np.exp(probs))
                if self.sampler is not None
                else logits.argmax()
            )
            logp = float(probs[index])
        action = ACTIONS[index]
        self.period_steps = action.period
        self.policy.update(up=action.up, down=action.down)
        self.stroke_high = HOVER + (action.height_mm - 58) * 0.001
        if n % 3 == 0:
            self.loaded_retreat_steps = action.wrist
            self.task.transfer_profile = replace(
                self.profile,
                steps=action.fingers,
                shift_start=self.profile.shift_start + action.shift,
                shift_end=self.profile.shift_end + action.shift,
            )
        else:
            self.lengths[n % 3] = super().segment_steps()[n % 3]
        self.plan.append(
            {
                "obs": obs,
                "action": index,
                "logp": logp,
                "reward": 0.0,
                "cut": n + 1,
                "target_s": action.period / 100,
                "wrist": self.loaded_retreat_steps,
                "transfer": asdict(self.task.transfer_profile),
            }
        )

    def segment_steps(self):
        if not self.plan:
            self.next_cut()
        self.lengths = list(super().segment_steps())
        return self.lengths

    def decide(self):
        super().decide()
        self.window += ACTIONS[self.plan[-1]["action"]].window_delta
        self.events[-1]["lift_window_steps"] = self.window

    def separate(self):
        super().separate()
        event = self.events[-1]
        last = self.interval
        if len(self.events) > 1:
            prev = self.events[-2]
            self.error = float(event["material_y_mm"] - prev["material_y_mm"] - self.pitch * 1000)
            self.interval = round(event["time_s"] - prev["time_s"], 5)
        self.plan[-1]["reward"] = slice_score(event, self.error, self.interval, last)
        if len(self.events) < 9:
            self.next_cut()


def evaluate(cfg, seed, folder=None):
    r = Adaptive(cfg, seed)
    try:
        result = dual(3, robot=r)
    except RuntimeError as e:
        metrics = {
            "success": False,
            "cuts": len(r.events),
            "reason": str(e),
            "seconds": round(r.d.time, 2),
        }
        if r.plan:
            r.plan[-1]["reward"] -= 8
    else:
        report = result[-1]
        report.update(
            guide=r.guide_report(),
            assembly=r.metadata(),
            duration_s=round(r.d.time, 3),
            policy={**cfg["policy"], "period_steps": ACTIONS[0].period},
            scheduler="ppo" if r.scheduler else "control",
            timing_actions=cfg["actions"],
            decisions=r.steps,
            coordination=r.plan,
            reseat=r.task.reseat_policy.events,
            follow_limit_mm_s=r.follow_limit_mm_s,
        )
        metrics = stats(report)
        rows = result[-2]
        dt = np.diff([row[1] for row in rows])
        dv = np.diff([row[3] for row in rows], axis=0)
        acc = dv[dt > 1e-6] / dt[dt > 1e-6, None]
        rms = float(np.sqrt(np.mean(acc**2)))
        metrics.update(acc_rms_rad_s2=rms, peak_force_n=r.peak_contact)
        r.plan[-1]["reward"] += (
            5
            + (22.48 - metrics["seconds"])
            - 2 * metrics["max_error_mm"]
            - metrics["peak_drift_mm"]
            - 20 * metrics["interval_range_s"]
            - 0.015 * rms
            - 8 * max(0, 0.9 - metrics["contact"])
        )
        if folder:
            folder.mkdir()
            save(folder, *result)
    return {"metrics": metrics, "steps": r.plan, "seed": seed}


def collect(folder, cfg, seeds, workers):
    folder.mkdir(parents=True)
    write_json(folder / "model.json", cfg)

    def worker(pair):
        i, seed = pair
        path = folder / str(i)
        path.mkdir()
        write_json(path / "seed.json", seed)
        with (path / "log").open("wb") as log:
            for attempt in range(2):
                try:
                    subprocess.run(
                        [sys.executable, "-m", "cooking.coordination", "--worker", str(path)],
                        check=True,
                        timeout=120,
                        stdout=log,
                        stderr=log,
                    )
                    return read(path / "episode.json")
                except subprocess.TimeoutExpired:
                    if attempt:
                        raise

    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(worker, enumerate(seeds)))


def train(path, rounds, workers):
    from .neural import PPO, export

    path.mkdir(parents=True)
    cfg = baseline()
    ppo = PPO(35, inputs=INPUTS, actions=len(ACTIONS))
    for i in range(rounds):
        cfg["scheduler"] = export(ppo.actor)
        start = 35000 + i * workers
        episodes = collect(path / f"round{i}", cfg, range(start, start + workers), workers)
        info = ppo.update(episodes)
        info.update(
            cuts=[e["metrics"]["cuts"] for e in episodes],
            completed=sum(e["metrics"]["success"] for e in episodes),
        )
        write_json(path / f"round{i}/update.json", info)
        cfg["scheduler"] = export(ppo.actor)
        write_json(path / f"actor{i + 1}.json", cfg)
        print(i, info, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--worker", type=Path, help=argparse.SUPPRESS)
    p.add_argument("--model", type=Path, help="Exported actor, omit for the 34 control")
    p.add_argument("--output", type=Path, help="New directory for results")
    p.add_argument("--seed", type=int, help="Scheduler sampling seed, omit for greedy selection")
    p.add_argument("--samples", type=int, help="Evaluate consecutive scheduler seeds without recording")
    p.add_argument("--base-seed", type=int, help="Sample the frozen 28-series residual policy")
    p.add_argument("--train", type=int)
    p.add_argument("--workers", type=int, default=8)
    a = p.parse_args()
    if a.worker:
        path = a.worker
        episode = evaluate(read(path.parent / "model.json"), read(path / "seed.json"))
        write_json(path / "episode.json", episode)
        return
    if not a.output or a.workers < 1:
        p.error("Provide a new --output directory and positive worker count")
    if a.train is not None:
        if (
            a.train < 1
            or a.model
            or a.seed is not None
            or a.base_seed is not None
            or a.samples is not None
        ):
            p.error("Training starts from the fixed baseline and needs at least one round")
        train(a.output, a.train, a.workers)
        return
    cfg = read(a.model) if a.model else baseline()
    if a.base_seed is not None:
        cfg["seed"] = a.base_seed
    if a.samples is not None:
        if not cfg.get("scheduler") or a.samples < 1 or a.seed is None:
            p.error("A sampling batch needs --model, --seed and a positive --samples count")
        episodes = collect(a.output, cfg, range(a.seed, a.seed + a.samples), a.workers)
        print("Completed", sum(e["metrics"]["success"] for e in episodes), "of", a.samples)
        return
    a.output.mkdir(parents=True)
    write_json(a.output / "model.json", cfg)
    episode = evaluate(cfg, a.seed, a.output / "evaluation")
    write_json(a.output / "episode.json", episode)
    print(episode["metrics"])


if __name__ == "__main__":
    main()
