"""Learned proprioceptive load proxy for a complete Hand 2.2 regrasp.

Training labels and the independent evaluator may inspect simulated contact.
Deployed policy observations contain only q, velocity, and known joint targets.
Every contact-related gate in Regrasp receives the proxy, never reference load.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET
from copy import deepcopy

import mujoco as mj
import numpy as np

from .cutting.setup750 import Slicer750
from .metrics import evaluate
from .regrasp import Regrasp

IDS = np.arange(4, 16).reshape(3, 4)
FINGERS = ("index", "middle", "ring")


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def read(path):
    return json.loads(path.read_text())


def reference_load(robot):
    """Evaluator/label code only. No result is passed to the deployed controller."""
    result, wrench = np.zeros(3), np.empty(6)
    for i, contact in enumerate(robot.d.contact):
        if robot.food not in contact.geom:
            continue
        other = contact.geom2 if contact.geom1 == robot.food else contact.geom1
        finger = robot.pads.get(robot.m.geom_bodyid[other])
        if finger is not None:
            mj.mj_contactForce(robot.m, robot.d, i, wrench)
            result[finger] += max(0., wrench[0])
    return result


def proprio(q, velocity, nominal_target, sent_target):
    """Explicit whitelist: four joints per finger, no simulator object argument."""
    arrays = [np.asarray(a, float) for a in (q, velocity, nominal_target, sent_target)]
    if any(a.shape != (3, 4) or not np.isfinite(a).all() for a in arrays):
        raise ValueError("Expected finite (3,4) joint arrays")
    q, v, target, sent = arrays
    return np.concatenate((q, v, target - q, sent - q), axis=1)


def history_features(history):
    if not len(history):
        raise ValueError("Empty proprioceptive history")
    return np.concatenate([history[max(0, len(history) - 1 - lag)] for lag in (0, 1, 4)]
                          + [np.eye(3)], axis=1)


def sequence_features(raw):
    index = np.arange(len(raw))
    identity = np.broadcast_to(np.eye(3), (len(raw), 3, 3))
    return np.concatenate([raw[np.maximum(0, index - lag)] for lag in (0, 1, 4)] + [identity], axis=2)


class LoadProxy:
    def __init__(self, model):
        self.mean, self.scale = np.array(model["mean"]), np.array(model["scale"])
        self.weights = [(np.array(w), np.array(b)) for w, b in model["weights"]]
        self.history = []

    def observe(self, observation):
        self.history.append(observation.copy())
        self.history = self.history[-5:]
        x = np.clip((history_features(self.history) - self.mean) / self.scale, -10, 10)
        for i, (w, b) in enumerate(self.weights):
            x = x @ w.T + b
            if i < len(self.weights) - 1:
                x = np.tanh(x)
        return np.clip(x[:, 0], 0., 4.)


class ProprioRegrasp(Regrasp):
    def observe(self):
        value = super().observe()
        value["estimated_load_n"] = value.pop("fingertip_tactile_n")
        return value


class Stepper:
    """Same servo physics in teacher and student. Only the return channel changes.

    Audit contact values are recorded, but only teacher mode can return them.
    No true-force abort or completion check is used in student mode.
    """

    def __init__(self, robot, proxy=None, *, teacher=False, audit=reference_load):
        if teacher == (proxy is not None):
            raise ValueError("Choose either privileged teacher or proprioceptive student")
        self.r, self.proxy, self.teacher, self.audit = robot, proxy, teacher, audit
        self.raw, self.reference, self.estimated = [], [], []
        self.commands, self.rows = [], []

    def __call__(self, steps=5):
        r = self.r
        m, d = r.m, r.d
        dofs = m.jnt_dofadr[m.actuator_trnid[:, 0]]
        reference = np.zeros(3)
        for _ in range(steps):
            ctrl = r.targets + d.qfrc_bias[dofs] / m.actuator_gainprm[:, 0]
            d.ctrl[:] = np.clip(ctrl, *m.actuator_ctrlrange.T)
            r.before_step()
            mj.mj_step(m, d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
                raise RuntimeError("Unstable simulation")
            # Physically separate audit channel; the actor never receives it.
            reference += self.audit(r)
        reference /= steps
        mj.mj_forward(m, d)
        raw = proprio(d.qpos[r.hand.q[IDS]], d.qvel[r.hand.v[IDS]],
                      r.targets[r.hand.u[IDS]], d.ctrl[r.hand.u[IDS]])
        estimated = reference.copy() if self.teacher else self.proxy.observe(raw)
        self.raw.append(raw)
        self.reference.append(reference)
        self.estimated.append(estimated.copy())
        self.commands.append(r.targets.copy())
        self.rows.append({"phase": r.task.phase, "time_s": d.time,
                          "qpos": d.qpos.copy(), "qvel": d.qvel.copy(),
                          "joint_position": d.qpos[r.hand.q].copy(),
                          "wrist_position_world": d.body("l_wrist").xpos.copy(),
                          "fingertip_position_world": d.site_xpos[r.tips].copy(),
                          "food_world": d.body("potato").xpos.copy(),
                          "profile_deg": r.profile_angles(),
                          "retreat_direction_world": np.array([0., 1., 0.])})
        return estimated


def construct(spec, model=None, *, audit=reference_load):
    r = Slicer750(height=spec["height_mm"] / 1000)
    r.m.dof_frictionloss[r.hand.v] = spec.get("friction_nm", 0.)
    r.task.stride = spec.get("stride_mm", 10.) / 1000
    if spec.get("no_food", False):
        r.m.geom_contype[r.food] = r.m.geom_conaffinity[r.food] = 0
        joint = r.m.body_jntadr[r.m.body("potato").id]
        r.d.qpos[r.m.jnt_qposadr[joint] + 2] -= 10
        mj.mj_forward(r.m, r.d)
    proxy = LoadProxy(model) if model is not None else None
    stepper = Stepper(r, proxy, teacher=model is None, audit=audit)
    r.step = stepper
    # This task uses the existing geometric plan; every use of task.loads now
    # comes from Stepper. Its measured robot kinematics are derivable from q.
    r.task.__class__ = ProprioRegrasp
    if model is None and spec.get("target_n", .55) != .55:
        target = spec["target_n"]
        def regulate_teacher():
            r.task.tips[:, 2] += np.clip((r.task.loads - target) * .00018, -.00012, .00012)
        r.task.regulate = regulate_teacher
    # Deliberately make the old contact-returning helper unavailable to task code.
    def forbidden():
        raise AssertionError("Deployed task must not call robot.forces()")
    r.forces = forbidden
    return r, stepper


def trajectory(stepper):
    data = {k: np.array([row[k] for row in stepper.rows]) for k in stepper.rows[0]}
    data.update(proprio=np.array(stepper.raw), reference_load_n=np.array(stepper.reference),
                estimated_load_n=np.array(stepper.estimated), commands=np.array(stepper.commands))
    return data


def run(spec, folder, model=None, *, negative=True, audit=reference_load):
    r, recorder = construct(spec, model, audit=audit)
    error = None
    try:
        for _ in r.task.run():
            pass
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as exc:
        error = str(exc)
    data = trajectory(recorder)
    # Evaluation-only mapping: never feed this view back into the controller.
    evaluation = {**data, "fingertip_tactile_n": data["reference_load_n"]}
    if error is None:
        report = evaluate(evaluation, r.task)
        hold = data["reference_load_n"][data["phase"] == "HOLD"]
        final_supported = len(hold) >= 20 and bool(np.all((hold[-20:] > .38) & (hold[-20:] < .75)))
        transfer = data["reference_load_n"][data["phase"] == "RELEASE_MOVE"]
        unloaded = len(transfer) >= 95 and bool(np.max(transfer[54:95]) <= .05)
        no_overload = bool(np.max(data["reference_load_n"]) < 3.)
        extra = {"final_actual_load_band": final_supported, "actual_transfer_unloaded": unloaded,
                 "no_actual_overload": no_overload}
        report["independent_contact_checks"] = extra
        report["failed"].extend(k for k, passed in extra.items() if not passed)
        report["success"] = not report["failed"]
    else:
        report = {"success": False, "failed": [error], "last_phase": recorder.rows[-1]["phase"]}
    report.update(spec=spec, controller="reference_teacher" if model is None else "proprioceptive_load_proxy",
                  duration_s=float(r.d.time), controller_finished=error is None,
                  peak_reference_force_n=float(data["reference_load_n"].max()),
                  reference_mae_n=float(np.mean(np.abs(data["estimated_load_n"] - data["reference_load_n"]))),
                  reference_used_by_student=False)
    folder.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(folder / "rollout.npz", **data)
    (folder / "scene.xml").write_text(ET.tostring(r.root, encoding="unicode"))
    write(folder / "report.json", report)
    if model is None and negative:
        free, free_recorder = construct(spec)
        free.m.geom_contype[free.food] = free.m.geom_conaffinity[free.food] = 0
        body = free.m.body("potato").id
        j = free.m.body_jntadr[body]
        free.d.qpos[free.m.jnt_qposadr[j] + 2] -= 10
        mj.mj_forward(free.m, free.d)
        for command, row in zip(recorder.commands, recorder.rows):
            free.task.phase = row["phase"]
            free.targets[:] = command
            free.step()
        np.savez_compressed(folder / "no_food.npz", **trajectory(free_recorder))
    return report


def specs():
    train = [dict(height_mm=h, target_n=.55) for h in (40, 46, 52, 58, 64)]
    train += [dict(height_mm=52, target_n=f) for f in (.45, .65)]
    train += [dict(height_mm=52, friction_nm=f) for f in (.0005, .001)]
    validation = [dict(height_mm=h) for h in (43, 55, 61)]
    return [(f"train-{i}", {**s, "split": "train"}) for i, s in enumerate(train)] + [
        (f"validation-{i}", {**s, "split": "validation"}) for i, s in enumerate(validation)]


def collect(folder, workers):
    folder.mkdir(parents=True, exist_ok=False)
    write(folder / "protocol.json", {"observations": ["q", "velocity", "nominal_target-current", "sent_target-current"],
          "history_lags_ms": [0, 10, 40], "supervision": "reference normal load; training labels only",
          "split_unit": "entire physical rollout and its no-food counterfactual", "cases": specs()})
    def worker(item):
        name, spec = item
        request = folder / (name + ".json")
        write(request, spec)
        with (folder / (name + ".log")).open("w") as log:
            subprocess.run([sys.executable, "-m", "cooking.proprio_regrasp", "teacher", str(folder / name),
                            "--spec", str(request)], check=True, stdout=log, stderr=log)
        report = read(folder / name / "report.json")
        print(name, report, flush=True)
        return report
    with ThreadPoolExecutor(workers) as pool:
        reports = list(pool.map(worker, specs()))
    write(folder / "collection.json", reports)


def training_arrays(folder):
    groups = {"train": [[], []], "validation": [[], []]}
    sources = []
    for case in sorted(folder.glob("*/report.json")):
        meta = read(case)
        split = meta["spec"]["split"]
        for filename in ("rollout.npz", "no_food.npz"):
            path = case.parent / filename
            with np.load(path, allow_pickle=False) as data:
                x = sequence_features(data["proprio"])
                y = data["reference_load_n"]
                if filename == "no_food.npz" and np.any(y):
                    raise ValueError("No-food counterfactual contains reference contact")
            # Build history before thinning, preserve the 10/40ms input lags.
            stride = 2 if split == "train" else 1
            groups[split][0].append(x[::stride].reshape(-1, x.shape[-1]))
            groups[split][1].append(y[::stride].reshape(-1, 1))
            sources.append({"path": str(path), "split": split, "frames": len(x)})
    return {s: (np.concatenate(x), np.concatenate(y)) for s, (x, y) in groups.items()}, sources


def train(data_folder, output):
    import torch
    from torch import nn
    from .neural import export
    if output.exists():
        raise ValueError("Model output must be a new file")
    torch.set_num_threads(1)
    torch.manual_seed(39)
    arrays, sources = training_arrays(data_folder)
    x, y = arrays["train"]
    mean, scale = x.mean(0), np.maximum(x.std(0), 1e-4)
    tx = torch.tensor(np.clip((x - mean) / scale, -10, 10), dtype=torch.float32)
    ty = torch.tensor(y, dtype=torch.float32)
    vx, vy = arrays["validation"]
    vx = torch.tensor(np.clip((vx - mean) / scale, -10, 10), dtype=torch.float32)
    vy = torch.tensor(vy, dtype=torch.float32)
    net = nn.Sequential(nn.Linear(tx.shape[1], 32), nn.Tanh(), nn.Linear(32, 16), nn.Tanh(), nn.Linear(16, 1))
    optimizer = torch.optim.Adam(net.parameters(), lr=.005)
    best, best_state, best_epoch = float("inf"), None, None
    history = []
    for epoch in range(601):
        predicted = net(tx)
        weights = 1 + 2 * (ty > 1).float()
        loss = (weights * (predicted - ty).square()).mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        if epoch % 25 == 0:
            with torch.no_grad():
                error = (net(vx).clamp(0, 4) - vy).abs()
                val_loss = float(error.square().mean())
                row = {"epoch": epoch, "train_mse": float(loss.detach()), "validation_mse": val_loss,
                       "validation_mae_n": float(error.mean()), "validation_p95_n": float(torch.quantile(error, .95))}
            history.append(row)
            print(row, flush=True)
            if val_loss < best:
                best, best_state, best_epoch = val_loss, deepcopy(net.state_dict()), epoch
    net.load_state_dict(best_state)
    model = {"schema": "q-v-nominal_error-sent_error-lags0_10_40ms-finger_id-v1",
             "mean": mean.tolist(), "scale": scale.tolist(), "weights": export(net),
             "seed": 39, "selected_epoch": best_epoch, "sources": sources,
             "training_rows": len(x), "validation_rows": len(vx),
             "privileged_labels_only": True, "input_features": 51}
    write(output, model)
    write(output.with_suffix(".training.json"), history)
    return model


def test_specs():
    return [dict(height_mm=h) for h in (49, 52, 57, 66)] + [
        dict(height_mm=52, friction_nm=.00075),
        dict(height_mm=52, friction_nm=.0015),
        dict(height_mm=52, stride_mm=8),
        dict(height_mm=52, stride_mm=12)]


def test_model(model_path, output):
    output.mkdir(parents=True, exist_ok=False)
    model = read(model_path)
    summaries = []
    for i, spec in enumerate(test_specs()):
        result = run(spec, output / f"student-{i}", model, negative=False)
        print(i, result, flush=True)
        summaries.append(result)
    write(output / "summary.json", summaries)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("collect", "teacher", "student", "train", "test"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--spec", type=Path)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--data", type=Path)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    if args.action == "collect":
        collect(args.output, args.workers)
    elif args.action == "train":
        if not args.data: parser.error("Training requires --data")
        train(args.data, args.output)
    elif args.action == "test":
        if not args.model: parser.error("Testing requires --model")
        test_model(args.model, args.output)
    else:
        spec = read(args.spec) if args.spec else {"height_mm": 52}
        model = read(args.model) if args.model else None
        if args.action == "student" and model is None:
            parser.error("Student requires --model")
        print(run(spec, args.output, model), flush=True)


if __name__ == "__main__":
    main()
