"""Passive, proprioception-only contact detection benchmark in the 750 simulation.

The original force-driven task is unchanged. Labels and task phases are audit
data, never detector inputs. No hardware interfaces are used.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from .assets import CUTTING
from .coordination import Adaptive, baseline, read
from .cutting.run import dual

FINGERS = ("index", "middle", "ring")
DT = 0.002
FORCE_THRESHOLD = 0.05


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def reference(r):
    """Reference only: distal-pad contact with the currently held potato."""
    loads = np.zeros(3)
    other = np.zeros(3)
    guard = 0.0
    wrench = np.empty(6)
    for i, c in enumerate(r.d.contact):
        mj.mj_contactForce(r.m, r.d, i, wrench)
        force = max(0.0, wrench[0])
        if r.shield in c.geom and r.blade in c.geom:
            guard += force
        for g, partner in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            finger = r.pads.get(r.m.geom_bodyid[g])
            if finger is not None:
                (loads if partner == r.food else other)[finger] += force
    return loads, other, guard


class Recorder:
    def __init__(self, r, passive=True):
        self.rows = []
        self.commands = []
        self.phases = []
        self.r = r
        before, forces, step = r.before_step, r.forces, r.step
        self.ids = np.arange(4, 16).reshape(3, 4)

        def before_step():
            if passive:
                before()
            # mj_step evaluates forces at this state before integrating q/v.
            self.pre = (
                r.d.time,
                r.d.qpos[r.hand.q[self.ids]].copy(),
                r.d.qvel[r.hand.v[self.ids]].copy(),
            )

        def measure():
            load, other, guard = reference(r)
            self.rows.append(
                (*self.pre, r.d.qfrc_actuator[r.hand.v[self.ids]].copy(),
                 load, other, guard, r.task.phase)
            )
            return forces() if passive else load

        def record_step(steps=5):
            self.commands.append(r.targets.copy())
            self.phases.append(r.task.phase)
            return step(steps)

        r.before_step = before_step
        r.forces = measure
        r.step = record_step

    def save(self, path):
        cols = list(zip(*self.rows))
        names = ("time_s", "q", "v", "tau_nm", "reference_n", "other_contact_n", "guard_n", "phase")
        np.savez_compressed(path, **dict(zip(names, cols)), commands=self.commands,
                            command_phase=self.phases)


def collect_one(folder, spec):
    start = time.monotonic()
    cfg = read(CUTTING / "ppo35/actor5.json") if spec["scene"] == "35a" else baseline()
    cfg["seed"] = spec["seed"]
    r = Adaptive(cfg, None)
    rec = Recorder(r)
    success, reason = True, None
    try:
        dual(3, robot=r)
    except (RuntimeError, ValueError) as exc:
        success, reason = False, str(exc)
    rec.save(folder / "contact.npz")
    meta = {**spec, "task_success": success, "task_reason": reason,
            "cuts": len(r.events), "samples": len(rec.rows), "seconds": r.d.time}
    # Open-loop negative control: same targets, initial model, potato relocated
    # and made noncolliding. Keep all other contacts, gravity and servos.
    free = Adaptive(cfg, None)
    free.m.geom_contype[free.food] = 0
    free.m.geom_conaffinity[free.food] = 0
    body = free.m.body("potato").id
    joint = free.m.body_jntadr[body]
    free.d.qpos[free.m.jnt_qposadr[joint] + 2] -= 10
    mj.mj_forward(free.m, free.d)
    negative = Recorder(free, passive=False)
    free_reason = None
    try:
        for command, phase in zip(rec.commands, rec.phases):
            free.targets[:] = command
            free.task.phase = phase
            free.step()
    except (RuntimeError, ValueError) as exc:
        free_reason = str(exc)
    negative.save(folder / "no_potato.npz")
    meta.update(negative_samples=len(negative.rows), negative_reason=free_reason,
                wall_seconds=round(time.monotonic() - start, 2))
    write(folder / "metadata.json", meta)
    return meta


def specifications():
    specs = []
    for split, seeds in (("train", [28019, 53000, 53001, 53002, 53003]),
                         ("validation", [53004, 53005]),
                         ("test", [53006, 53007, 53008, 53009])):
        specs.extend(dict(scene="34", seed=s, split=split) for s in seeds)
    specs.extend(dict(scene="35a", seed=s, split="test_shift")
                 for s in [53006, 53007, 53008, 53009])
    return specs


def collect(folder, workers, pilot=False, reuse=None):
    folder.mkdir(parents=True, exist_ok=False)
    specs = specifications()[:1] if pilot else specifications()
    write(folder / "protocol.json", {
        "sample_period_s": DT, "reference_threshold_n": FORCE_THRESHOLD,
        "inputs": "Each finger's four measured q, v, actuator torque channels; causal history only",
        "excluded_inputs": ["phase", "time", "reference force", "geometry", "target q", "constraint force"],
        "split_unit": "Whole run, including its matched no-potato replay",
        "specifications": specs,
        "torque_source": "qfrc_actuator on the 12 left-finger joint dofs, never qfrc_constraint",
        "synchronization": "Pre-integration q/v paired with that mj_step's actuator torque and contact solve; available after the 2ms step",
        "controller": "Existing truth-force-driven controller; detector is passive, not a closed-loop replacement",
        "negative_control": "Same saved joint targets, potato moved down 10m and collision disabled; no cuts or synthetic cutting drag",
    })
    sources = [Path(__file__), *Path(__file__).parent.glob("*.py"),
               *Path(__file__).parent.joinpath("cutting").glob("*.py")]
    write(folder / "source_hashes.json", {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                                         for p in sorted(set(sources))})

    def worker(spec):
        run = folder / f'{spec["scene"]}-{spec["seed"]}'
        source = reuse / run.name if reuse else None
        if source and (source / "metadata.json").is_file():
            old = read(source / "metadata.json")
            if all(old[k] == v for k, v in spec.items()):
                shutil.copytree(source, run)
                print(old, flush=True)
                return old
        run.mkdir()
        write(run / "spec.json", spec)
        with (run / "simulation.log").open("w") as log:
            subprocess.run([sys.executable, "-m", "cooking.contact_probe", "worker", str(run)],
                           check=True, stdout=log, stderr=log)
        result = read(run / "metadata.json")
        print(result, flush=True)
        return result

    with ThreadPoolExecutor(workers) as pool:
        results = list(pool.map(worker, specs))
    write(folder / "collection.json", results)


def causal_features(q, v, tau):
    """Three samples (now, 10 ms and 20 ms ago), no future padding."""
    raw = np.concatenate((q, v, tau), axis=-1)
    indices = np.arange(len(raw))
    return np.concatenate([raw[np.maximum(0, indices - lag)] for lag in (0, 5, 10)], axis=-1)


def design(x, mean, scale):
    z = np.clip((x - mean) / scale, -8, 8)
    return np.column_stack((np.ones(len(x)), z, z * z,
                            z[:, :4] * z[:, 8:12], z[:, 4:8] * z[:, 8:12]))


def fit_detector(runs, finger):
    x = np.concatenate([r["x"][::5, finger] for r in runs])
    y = np.concatenate([r["reference_n"][::5, finger] >= FORCE_THRESHOLD for r in runs])
    mean, scale = x.mean(0), np.maximum(x.std(0), 1e-5)
    a = design(x, mean, scale)
    # Equal total weight for contact and noncontact. A score is not a calibrated
    # probability. Fit only on training runs; validation selects decision rules.
    weights = np.where(y, 0.5 / y.mean(), 0.5 / (1 - y.mean()))
    regularizer = np.eye(a.shape[1]) * (0.01 * len(a))
    regularizer[0, 0] = 0
    coef = np.linalg.solve(a.T @ (weights[:, None] * a) + regularizer,
                           a.T @ (weights * y))
    return {"mean": mean.tolist(), "scale": scale.tolist(), "coef": coef.tolist()}


def scores(model, x):
    return design(x, np.asarray(model["mean"]), np.asarray(model["scale"])) @ model["coef"]


def decisions(score, threshold, persistence):
    """Causal hysteresis and consecutive-sample confirmation, initially off."""
    state, count = False, 0
    out = np.zeros(len(score), dtype=bool)
    for i, value in enumerate(score):
        change = value < threshold - 0.1 if state else value >= threshold
        count = count + 1 if change else 0
        if count >= persistence:
            state, count = not state, 0
        out[i] = state
    return out


def confusion(y, p):
    return np.array([np.sum(y & p), np.sum(~y & p), np.sum(y & ~p), np.sum(~y & ~p)], int)


def counts_report(counts):
    tp, fp, fn, tn = map(int, counts)
    return {"tp": tp, "fp": fp, "fn": fn, "tn": tn,
            "false_positive_rate": fp / (fp + tn) if fp + tn else None,
            "false_negative_rate": fn / (fn + tp) if fn + tp else None,
            "precision": tp / (tp + fp) if tp + fp else None}


def intervals(mask):
    changes = np.diff(np.r_[False, mask, False].astype(int))
    return list(zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)))


def event_metrics(y, p, minimum=10):
    """Delays for sustained states >=20 ms. No invented zero for preexisting predictions.

    A missed state has no matching prediction before its reference interval
    ends. Intervals at the recording boundary are censored where appropriate.
    """
    result = {}
    for name, truth, pred in (("onset", y, p), ("release", ~y, ~p)):
        delays, missed, preexisting, total = [], 0, 0, 0
        for start, end in intervals(truth):
            if start == 0 or end - start < minimum:
                continue
            total += 1
            if pred[start - 1]:
                preexisting += 1
                continue
            found = np.flatnonzero(pred[start:end])
            if len(found):
                delays.append(float(found[0] * DT * 1000))
            else:
                missed += 1
        result[name] = {"events": total, "missed": missed,
                        "preexisting_prediction": preexisting, "delays_ms": delays}
    bouts = intervals(p & ~y)
    result["false_positive_bouts"] = len(bouts)
    result["max_false_positive_bout_ms"] = max((b - a for a, b in bouts), default=0) * DT * 1000
    return result


def event_audit(r, finger, p, threshold=FORCE_THRESHOLD):
    force = r["reference_n"][:, finger]
    y = force >= threshold
    rows = []
    for start, end in intervals(y):
        if start == 0 or end - start < 10:
            continue
        found = np.flatnonzero(p[start:end])
        status = "preexisting" if p[start - 1] else "detected" if len(found) else "missed"
        rows.append({"run": r["name"], "finger": FINGERS[finger], "status": status,
                     "start_s": float(r["time_s"][start]), "duration_ms": (end - start) * DT * 1000,
                     "min_force_n": float(force[start:end].min()),
                     "max_force_n": float(force[start:end].max()), "phase": str(r["phase"][start]),
                     "delay_ms": float(found[0] * DT * 1000) if status == "detected" else None})
    return rows


def load_runs(folder):
    runs = []
    for path in sorted(folder.glob("*/metadata.json")):
        meta = read(path)
        for kind in ("contact", "no_potato"):
            with np.load(path.parent / f"{kind}.npz", allow_pickle=False) as data:
                r = {k: data[k] for k in ("time_s", "q", "v", "tau_nm", "reference_n", "guard_n", "phase")}
            if not np.allclose(np.diff(r["time_s"]), DT, atol=1e-8):
                raise ValueError(f"Nonuniform or duplicate samples: {path}")
            if kind == "no_potato" and np.any(r["reference_n"]):
                raise ValueError("Negative control contains potato contact")
            r.update(meta=meta, kind=kind, name=f"{path.parent.name}/{kind}")
            r["x"] = causal_features(r["q"], r["v"], r["tau_nm"])
            runs.append(r)
    return runs


def evaluate_runs(runs, models, force_threshold=FORCE_THRESHOLD):
    rows = []
    for r in runs:
        for finger, model in enumerate(models):
            score = scores(model, r["x"][:, finger])
            p = decisions(score, model["threshold"], model["persistence"])
            y = r["reference_n"][:, finger] >= force_threshold
            row = {"run": r["name"], "finger": FINGERS[finger],
                   **counts_report(confusion(y, p)), **event_metrics(y, p)}
            row["phase"] = {str(phase): counts_report(confusion(y[r["phase"] == phase], p[r["phase"] == phase]))
                            for phase in np.unique(r["phase"])}
            row["guard_contact"] = counts_report(confusion(y[r["guard_n"] > .05], p[r["guard_n"] > .05]))
            rows.append(row)
    return rows


def aggregate(rows):
    result = counts_report(np.sum([[r[k] for k in ("tp", "fp", "fn", "tn")] for r in rows], axis=0))
    for event in ("onset", "release"):
        delays = [d for r in rows for d in r[event]["delays_ms"]]
        result[event] = {k: sum(r[event][k] for r in rows)
                         for k in ("events", "missed", "preexisting_prediction")}
        result[event].update(detected_with_delay=len(delays),
                             median_ms=float(np.median(delays)) if delays else None,
                             p95_ms=float(np.percentile(delays, 95)) if delays else None,
                             max_ms=max(delays) if delays else None)
    result["false_positive_bouts"] = sum(r["false_positive_bouts"] for r in rows)
    result["max_false_positive_bout_ms"] = max((r["max_false_positive_bout_ms"] for r in rows), default=0)
    return result


def calibrate(runs):
    train = [r for r in runs if r["meta"]["split"] == "train"]
    validation = [r for r in runs if r["meta"]["split"] == "validation"]
    if not train or not validation:
        raise ValueError("Whole-run training and validation splits are required")
    models = []
    for finger in range(3):
        model = fit_detector(train, finger)
        val = [(scores(model, r["x"][:, finger]), r["reference_n"][:, finger] >= FORCE_THRESHOLD)
               for r in validation]
        candidates = []
        for threshold in np.linspace(.1, .9, 17):
            for persistence in (1, 3, 5):
                c = sum((confusion(y, decisions(score, threshold, persistence)) for score, y in val))
                tp, fp, fn, tn = c
                loss = .5 * (fp / (fp + tn) + fn / (fn + tp))
                candidates.append((float(loss), persistence, float(threshold)))
        loss, persistence, threshold = min(candidates)
        model.update(threshold=threshold, persistence=persistence, validation_balanced_error=loss)
        models.append(model)
    return models


def analyze(folder):
    runs = load_runs(folder)
    # Different random seeds can pick exactly the same discrete policy actions.
    # Do not call a byte-identical validation trajectory an independent test.
    seen, excluded = {}, {}
    for split in ("train", "validation", "test", "test_shift"):
        for r in runs:
            if r["meta"]["split"] != split or r["kind"] != "contact":
                continue
            digest = hashlib.sha256()
            for key in ("q", "v", "tau_nm", "reference_n"):
                digest.update(r[key].tobytes())
            key = digest.hexdigest()
            source = r["name"].split("/")[0]
            if split.startswith("test") and key in seen:
                excluded[source] = seen[key]
            else:
                seen.setdefault(key, source)
    runs = [r for r in runs if r["name"].split("/")[0] not in excluded]
    model_path = folder / "detector.json"
    if model_path.exists():
        models = read(model_path)["models"]
    else:
        models = calibrate(runs)
        write(model_path, {"method": "class-balanced quadratic ridge, causal 0/10/20ms history",
                           "reference_threshold_n": FORCE_THRESHOLD, "models": models})
    report = {"sample_period_s": DT, "reference_threshold_n": FORCE_THRESHOLD,
              "event_min_duration_ms": 20, "excluded_exact_duplicate_test_runs": excluded,
              "groups": {}}
    for split in ("train", "validation", "test", "test_shift"):
        selected = [r for r in runs if r["meta"]["split"] == split]
        if not selected:
            continue
        for kind in ("contact", "no_potato"):
            rows = evaluate_runs([r for r in selected if r["kind"] == kind], models)
            key = f"{split}/{kind}"
            report["groups"][key] = {
                "overall": aggregate(rows),
                "fingers": {f: aggregate([r for r in rows if r["finger"] == f]) for f in FINGERS},
                "runs": rows,
            }
    report["reference_sensitivity"] = {}
    test = [r for r in runs if r["meta"]["split"] in ("test", "test_shift") and r["kind"] == "contact"]
    report["test_summary"] = {}
    for kind in ("contact", "no_potato"):
        selected = [r for r in runs if r["meta"]["split"].startswith("test") and r["kind"] == kind]
        rows = evaluate_runs(selected, models)
        report["test_summary"][kind] = {
            "runs": len(selected), "duration_s": sum(len(r["q"]) * DT for r in selected),
            "overall": aggregate(rows),
            "fingers": {f: aggregate([r for r in rows if r["finger"] == f]) for f in FINGERS},
        }
    for threshold in (.01, .05, .08):
        report["reference_sensitivity"][str(threshold)] = aggregate(evaluate_runs(test, models, threshold))
    write(folder / "report.json", report)
    write(folder / "analysis_source_hash.json", {str(Path(__file__)): hashlib.sha256(Path(__file__).read_bytes()).hexdigest()})
    audit = []
    for r in runs:
        prediction = np.column_stack([decisions(scores(m, r["x"][:, f]), m["threshold"], m["persistence"])
                                      for f, m in enumerate(models)])
        continuous = np.column_stack([scores(m, r["x"][:, f]) for f, m in enumerate(models)])
        prediction_path = folder / (r["name"].replace("/", "-") + "-prediction.npz")
        np.savez_compressed(prediction_path,
                            time_s=r["time_s"], prediction=prediction, score=continuous)
        if r["meta"]["split"].startswith("test") and r["kind"] == "contact":
            for finger in range(3):
                audit.extend(event_audit(r, finger, prediction[:, finger]))
    write(folder / "test_contact_events.json", audit)
    for key, value in report["groups"].items():
        print(key, value["overall"], flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("collect", "worker", "analyze"))
    parser.add_argument("folder", type=Path)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--reuse-pilot", type=Path)
    args = parser.parse_args()
    if args.action == "worker":
        collect_one(args.folder, read(args.folder / "spec.json"))
    elif args.action == "analyze":
        analyze(args.folder)
    else:
        if args.workers < 1:
            parser.error("workers must be positive")
        collect(args.folder, args.workers, args.pilot, args.reuse_pilot)


if __name__ == "__main__":
    main()
