"""Full nine-cut comparison with proprioceptive finger and guard load proxies.

Reference contact is confined to teacher recordings and post-run audits.
The simulator retains its geometric cutting plant; this is not a claim of
removing every geometric assumption or of hardware readiness.
"""

import argparse
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys
import hashlib
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .assets import CUTTING, OUTPUTS
from .coordination import Adaptive
from .cutting.run import pose, save
from .proprio_regrasp import IDS, LoadProxy, ProprioRegrasp, proprio, read, write


def contact_audit(r):
    """All channels here are evaluation-only for the student."""
    loads, guard, bad = np.zeros(3), 0., 0
    wrench = np.empty(6)
    food = r.m.geom("food").id
    for i, contact in enumerate(r.d.contact):
        mj.mj_contactForce(r.m, r.d, i, wrench)
        normal = max(0., wrench[0])
        if food in contact.geom:
            other = contact.geom2 if contact.geom1 == food else contact.geom1
            finger = r.pads.get(r.m.geom_bodyid[other])
            if finger is not None:
                loads[finger] += normal
        if r.blade in contact.geom:
            if r.shield in contact.geom:
                guard += normal
            elif any(g in r.hand_geoms for g in contact.geom):
                bad += int(normal > 1e-6)
    return np.r_[loads, guard, bad]


def observations(r):
    h, a, d = r.hand, r.right, r.d
    fingers = proprio(d.qpos[h.q[IDS]], d.qvel[h.v[IDS]], r.targets[h.u[IDS]], d.ctrl[h.u[IDS]])
    arm = np.r_[d.qpos[a.q], d.qvel[a.v], r.targets[a.u] - d.qpos[a.q], d.ctrl[a.u] - d.qpos[a.q]]
    # Middle-finger proprioception helps separate the guard's lateral load.
    guard = np.r_[arm, fingers[1]]
    return fingers, guard


class GuardProxy:
    def __init__(self, model):
        self.mean, self.scale = np.array(model["mean"]), np.array(model["scale"])
        self.weights = [(np.array(w), np.array(b)) for w, b in model["weights"]]
        self.history = []
        self.zero_threshold = model.get("zero_threshold_n", .04)

    def observe(self, raw):
        self.history.append(raw.copy())
        self.history = self.history[-5:]
        x = np.concatenate([self.history[max(0, len(self.history) - 1 - lag)] for lag in (0, 1, 4)])
        x = np.clip((x - self.mean) / self.scale, -10, 10)
        for i, (w, b) in enumerate(self.weights):
            x = w @ x + b
            if i < len(self.weights) - 1:
                x = np.tanh(x)
        value = float(np.clip(x[0], 0, 6))
        return value if value >= self.zero_threshold else 0.


class Recorder:
    def __init__(self, robot, audit=contact_audit):
        self.r, self.audit = robot, audit
        self.raw, self.guard_raw, self.labels, self.estimates = [], [], [], []
        self.substeps, self.commands, self.times = [], [], []

    def sample_audit(self):
        r = self.r
        value = self.audit(r)
        self.substeps.append([r.d.time, len(r.events), float(r.section is not None),
                              *value, r.task.phase,
                              bool(r.section is not None and r.d.site("edge").xpos[2] < r.section.upper)])
        return value

    def record_step(self, label, estimated):
        fingers, guard = observations(self.r)
        self.raw.append(fingers)
        self.guard_raw.append(guard)
        self.labels.append(label.copy())
        self.estimates.append(estimated.copy())
        self.commands.append(self.r.targets.copy())
        self.times.append(self.r.d.time)

    def save(self, path):
        np.savez_compressed(path, proprio=self.raw, guard_proprio=self.guard_raw,
                            reference_load_n=np.array(self.labels)[:, :3],
                            reference_guard_n=np.array(self.labels)[:, 3],
                            estimated_load_n=np.array(self.estimates)[:, :3],
                            estimated_guard_n=np.array(self.estimates)[:, 3],
                            commands=self.commands, time_s=self.times)
        write(path.with_suffix(".audit.json"), self.substeps)


class ProprioCut(Adaptive):
    def attach(self, hand_model, guard_model, audit=contact_audit):
        self.hand_proxy, self.guard_proxy = LoadProxy(hand_model), GuardProxy(guard_model)
        self.task.__class__ = ProprioRegrasp
        self.recorder = Recorder(self, audit)
        self.contact_height = 0.  # unavailable; not used by control

    def forces(self):
        raise AssertionError("Student must not read contact-returning helper")

    def bias_compensation(self):
        """Nominal default; robustness benches can supply an independent model."""
        dofs = self.m.jnt_dofadr[self.m.actuator_trnid[:, 0]]
        return self.d.qfrc_bias[dofs]

    def after_physics_step(self):
        """Optional encoder/command observer; contact audit remains separate."""

    def step(self, steps=5):
        m, d = self.m, self.d
        audited = []
        for _ in range(steps):
            ctrl = self.targets + self.bias_compensation() / m.actuator_gainprm[:, 0]
            d.ctrl[:] = np.clip(ctrl, *m.actuator_ctrlrange.T)
            self.before_step()
            mj.mj_step(m, d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
                raise RuntimeError("Unstable simulation")
            self.after_physics_step()
            audited.append(self.recorder.sample_audit())
        mj.mj_forward(m, d)
        fingers, guard = observations(self)
        loads = self.hand_proxy.observe(fingers)
        self.contact_force = self.guard_proxy.observe(guard)
        self.peak_contact = max(self.peak_contact, self.contact_force)
        self.recorder.record_step(np.r_[np.mean(audited, axis=0)[:3], audited[-1][3]],
                                  np.r_[loads, self.contact_force])
        if self.contact_force > 3:
            raise RuntimeError(f"Estimated guard load {self.contact_force:.2f} N")
        if self.section is not None:
            edge = d.site("edge").xpos
            gap = self.guide_y() - self.blade_y()
            if abs(gap) > .00035:
                raise RuntimeError("Blade left the guard tracking tolerance")
            self.samples.append((self.contact_force, gap, edge[1], edge[2] < self.section.upper))
        return loads

    def run(self, cycles=3):
        # The original Slicer750.run reads simulator contact pairs to certify
        # the fixed grasp. That certification belongs in an audit, not control.
        for phase in self.motion(cycles):
            self.max_palm_z = max(self.max_palm_z, float(self.palm_normal()[2]))
            if self.max_palm_z > -.35:
                raise RuntimeError("Palm rotated away from the top of the grip")
            yield phase


def attach_teacher_recording(r):
    rec = Recorder(r)
    original_forces, original_step = r.forces, r.step
    def forces():
        try:
            return original_forces()
        finally:
            rec.sample_audit()
    def step(steps=5):
        start = len(rec.substeps)
        try:
            return original_step(steps)
        finally:
            frames = rec.substeps[start:]
            if frames:
                values = np.array([f[3:8] for f in frames], float)
                label = np.r_[values[:, :3].mean(0), values[-1, 3]]
                rec.record_step(label, label)
    r.forces, r.step = forces, step
    return rec


def export_partial(r, rows, folder, report):
    root = deepcopy(r.root)
    root.find("worldbody").remove(root.find(".//body[@name='potato']"))
    root.find("contact").remove(root.find(".//exclude[@body2='potato']"))
    root.find("asset").remove(root.find(".//mesh[@name='potato']"))
    meshes = {f"stock_{i}": mesh for i, mesh in enumerate(r.stocks)}
    meshes.update({f"part_{i}": mesh for i, mesh in enumerate(r.slices, 1)})
    expected = deepcopy(report)
    save(folder, root, meshes, rows, report)
    # The old save() assumes success; restore the actual outcome for failures.
    report.update(expected)
    write(folder / "report.json", report)


def run(seed, folder, hand_model=None, guard_model=None, audit=contact_audit, robot_class=ProprioCut, reference_class=Adaptive):
    folder.mkdir(parents=True, exist_ok=False)
    cfg = read(CUTTING / "ppo35/actor5.json")
    cfg["seed"] = seed
    student = hand_model is not None
    r = robot_class(cfg, None) if student else reference_class(cfg, None)
    if student:
        r.attach(hand_model, guard_model, audit)
        rec = r.recorder
    else:
        rec = attach_teacher_recording(r)
    (folder / "initial_scene.xml").write_text(ET.tostring(r.root, encoding="unicode"))
    dofs = r.m.jnt_dofadr[r.m.actuator_trnid[:, 0]]
    initial_bias = r.bias_compensation() if student else r.d.qfrc_bias[dofs]
    initial_ctrl = np.clip(r.targets + initial_bias / r.m.actuator_gainprm[:, 0], *r.m.actuator_ctrlrange.T)
    np.savez_compressed(folder / "initial_state.npz", qpos=r.d.qpos, qvel=r.d.qvel, ctrl=initial_ctrl)
    rows, fault = [], None
    grip_valid = True
    min_grip_fingers = 5
    initial = r.d.body("potato").xpos.copy()
    food_drift = 0.
    def snapshot(phase):
        nonlocal food_drift, grip_valid, min_grip_fingers
        n, d = len(r.slices), r.d
        food_drift = max(food_drift, np.linalg.norm(d.body("potato").xpos - initial))
        active = {f"stock_{n}": pose(d, "potato")}
        active.update({f"part_{j}": pose(d, f"slice_{j}") for j in range(1, n + 1)})
        rows.append((phase, d.time, d.qpos[:r.m.nu].copy(), d.qvel[:r.m.nu].copy(), active, r.task.loads.copy()))
        if phase in ("CUT_DOWN", "SPLIT", "CUT_UP"):
            grip = r.m.geom("grip").id
            fingers = set()
            for contact in d.contact:
                if grip in contact.geom and contact.dist <= 0:
                    other = contact.geom2 if contact.geom1 == grip else contact.geom1
                    name = r.m.body(r.m.geom_bodyid[other]).name
                    if name.startswith("right_finger"):
                        fingers.add(name.split("_")[1])
            min_grip_fingers = min(min_grip_fingers, len(fingers))
            grip_valid &= {"finger1", "finger2"}.issubset(fingers) and len(fingers) >= 4
    snapshot("READY")
    try:
        for phase in r.run(3):
            gap = r.clearance()
            r.min_gap = min(r.min_gap, gap)
            if gap < .002:
                raise RuntimeError("Insufficient knife-hand clearance")
            snapshot(phase)
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as exc:
        fault = str(exc)
        snapshot("STOPPED")
    finished = fault is None and len(r.events) == 9 and len(r.groups) == 3 and rows[-1][0] == "HOLD"
    numeric = np.array([x[:8] for x in rec.substeps], float)
    phases = np.array([x[8] for x in rec.substeps])
    loaded = np.isin(phases, ("SUPPORT_RETREAT", "HOLD"))
    actual = numeric[:, 3:6]
    actual_guard = numeric[:, 6]
    inside = np.array([bool(x[9]) for x in rec.substeps])
    true_fractions = []
    for cut in range(len(r.events)):
        mask = (numeric[:, 1] == cut) & inside
        true_fractions.append(float(np.mean(actual_guard[mask] > 0)) if mask.any() else 0.)
    end_loads = np.array(rec.labels)[-20:, :3]
    checks = {"nine_cuts_and_three_regrasps": bool(finished), "food_drift": bool(food_drift < .005),
              "no_true_overload": bool(actual.max() < 3 and actual_guard.max() <= 3),
              "true_support": bool(np.all(actual[loaded] > .08)) if loaded.any() else False,
              "no_knife_hand_contact": bool(np.sum(numeric[:, 7]) == 0),
              "grip_contacts": bool(grip_valid),
              "true_guard_contact": bool(finished and min(true_fractions, default=0.) >= .5),
              "final_actual_load_band": bool(finished and len(end_loads) == 20 and np.all((end_loads > .38) & (end_loads < .75)))}
    report = {"success": all(checks.values()), "controller_finished": bool(finished), "reason": fault,
              "checks": checks, "cuts": len(r.events), "regrasps": len(r.groups), "duration_s": float(r.d.time),
              "base_seed": seed, "mode": "student" if student else "original_35a", "events": r.events,
              "true_guard_peak_n": float(actual_guard.max()), "true_finger_peak_n": float(actual.max()),
              "true_guard_contact_fractions": true_fractions, "min_grip_fingers": min_grip_fingers,
              "food_drift_mm": float(food_drift * 1000), "coordination": r.plan,
              "reference_force_in_student_policy": False,
              "hand_proxy_source": ("cutting-augmented" if any(s.get("kind") == "full-cutting" for s in hand_model.get("sources", [])) else "39") if student else "reference",
              "guard_feedback": "estimated" if student else "reference"}
    labels, estimates = np.array(rec.labels), np.array(rec.estimates)
    report.update(true_cycle_finger_peak_n=float(labels[:, :3].max()),
                  estimated_finger_peak_n=float(estimates[:, :3].max()),
                  finger_mae_n=float(np.mean(np.abs(labels[:, :3] - estimates[:, :3]))),
                  guard_mae_n=float(np.mean(np.abs(labels[:, 3] - estimates[:, 3]))))
    if self_policy := r.task.reseat_policy:
        report["reseat"] = self_policy.events
    if finished:
        report["guide"] = r.guide_report()
        if student: report["guide"].pop("min_contact_above_edge_mm", None)
    rec.save(folder / "inputs.npz")
    if hasattr(r, "contact_history"):
        np.savez_compressed(folder / "contact_state.npz", samples=np.array(r.contact_history))
    export_partial(r, rows, folder, report)
    return report


def collect(folder, workers):
    folder.mkdir(parents=True, exist_ok=False)
    jobs = [(28019, "train"), (53000, "train"), (53001, "train"), (53002, "train"),
            (53003, "validation"), (53004, "validation")]
    write(folder / "splits.json", {str(seed): split for seed, split in jobs})
    def worker(job):
        seed, _ = job
        with (folder / f"{seed}.log").open("w") as log:
            subprocess.run([sys.executable, "-m", "cooking.proprio_cutting", "original", str(folder / str(seed)),
                            "--seed", str(seed)], stdout=log, stderr=log, check=True)
        report = read(folder / str(seed) / "report.json")
        print(seed, {k: report[k] for k in ("cuts", "regrasps", "controller_finished", "reason")}, flush=True)
        return report
    with ThreadPoolExecutor(workers) as pool:
        reports = list(pool.map(worker, jobs))
    write(folder / "summary.json", reports)


def train_guard(folder, output):
    import torch
    from torch import nn
    from .neural import export
    if output.exists(): raise ValueError("New model output required")
    torch.manual_seed(40)
    torch.set_num_threads(1)
    groups = {s: [[], []] for s in ("train", "validation")}
    sources = []
    for seed, split in read(folder / "splits.json").items():
        path = folder / seed / "inputs.npz"
        with np.load(path) as d:
            raw, y = d["guard_proprio"], d["reference_guard_n"]
        ids = np.arange(len(raw))
        x = np.concatenate([raw[np.maximum(0, ids - lag)] for lag in (0, 1, 4)], axis=1)
        groups[split][0].append(x)
        groups[split][1].append(y[:, None])
        sources.append({"path": str(path), "split": split})
    x, y = [np.concatenate(a) for a in groups["train"]]
    vx, vy = [np.concatenate(a) for a in groups["validation"]]
    mean, scale = x.mean(0), np.maximum(x.std(0), 1e-5)
    tx = torch.tensor(np.clip((x - mean) / scale, -10, 10), dtype=torch.float32)
    ty = torch.tensor(y, dtype=torch.float32)
    vx = torch.tensor(np.clip((vx - mean) / scale, -10, 10), dtype=torch.float32)
    vy = torch.tensor(vy, dtype=torch.float32)
    net = nn.Sequential(nn.Linear(x.shape[1], 48), nn.Tanh(), nn.Linear(48, 24), nn.Tanh(), nn.Linear(24, 1))
    optimizer = torch.optim.Adam(net.parameters(), lr=.003)
    best, state, epoch_best = float("inf"), None, 0
    history = []
    for epoch in range(801):
        prediction = net(tx)
        loss = ((prediction - ty).square() * (1 + (ty > 2).float())).mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        if epoch % 40 == 0:
            with torch.no_grad():
                err = (net(vx).clamp(0, 6) - vy).abs()
                value = float(err.square().mean())
                row = {"epoch": epoch, "validation_mse": value, "validation_mae_n": float(err.mean())}
            print(row, flush=True)
            history.append(row)
            if value < best:
                best, state, epoch_best = value, deepcopy(net.state_dict()), epoch
    net.load_state_dict(state)
    write(output, {"mean": mean.tolist(), "scale": scale.tolist(), "weights": export(net),
                   "epoch": epoch_best, "sources": sources, "input": "right-arm and middle-finger q/v/target errors, 0/10/40ms history"})
    write(output.with_suffix(".training.json"), history)


def train_hand(folder, output, transfer_weight=6.):
    import torch
    from torch import nn
    from .neural import export
    from .proprio_regrasp import training_arrays, sequence_features
    if output.exists(): raise ValueError("New model output required")
    torch.manual_seed(40)
    torch.set_num_threads(1)
    old, sources = training_arrays(OUTPUTS / "proprio39-data")
    groups = {s: [[old[s][0]], [old[s][1]], [np.ones(len(old[s][0]))]] for s in old}
    for seed, split in read(folder / "splits.json").items():
        path = folder / seed / "inputs.npz"
        with np.load(path) as d:
            x, y, times = sequence_features(d["proprio"]), d["reference_load_n"], d["time_s"]
        with np.load(folder / seed / "rollout.npz") as d:
            index = np.clip(np.searchsorted(d["time_s"], times, side="right") - 1, 0, len(d["phase"]) - 1)
            phase = d["phase"][index]
        # Fast lift/reseat occupies very few frames; weight these training
        # examples without making phase a deployed observation.
        weight = np.where(np.isin(phase, ("RELEASE_MOVE", "RESEAT", "SETTLE", "HOLD")), 6., 2.)
        weight[phase == "RELEASE_MOVE"] = transfer_weight
        groups[split][0].append(x.reshape(-1, 51))
        groups[split][1].append(y.reshape(-1, 1))
        groups[split][2].append(np.repeat(weight, 3))
        sources.append({"path": str(path), "split": split, "kind": "full-cutting"})
    x, y, weight = [np.concatenate(a) for a in groups["train"]]
    vx, vy, vw = [np.concatenate(a) for a in groups["validation"]]
    mean, scale = x.mean(0), np.maximum(x.std(0), 1e-4)
    tx = torch.tensor(np.clip((x - mean) / scale, -10, 10), dtype=torch.float32)
    ty = torch.tensor(y, dtype=torch.float32)
    tw = torch.tensor(weight[:, None], dtype=torch.float32)
    vx = torch.tensor(np.clip((vx - mean) / scale, -10, 10), dtype=torch.float32)
    vy = torch.tensor(vy, dtype=torch.float32)
    vw = torch.tensor(vw[:, None], dtype=torch.float32)
    net = nn.Sequential(nn.Linear(51, 32), nn.Tanh(), nn.Linear(32, 16), nn.Tanh(), nn.Linear(16, 1))
    optimizer = torch.optim.Adam(net.parameters(), lr=.003)
    best, state, best_epoch = float("inf"), None, 0
    history = []
    for epoch in range(1001):
        prediction = net(tx)
        loss = (tw * (prediction - ty).square()).mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        if epoch % 50 == 0:
            with torch.no_grad():
                error = (net(vx).clamp(0, 4) - vy).abs()
                value = float((vw * error.square()).mean())
                row = {"epoch": epoch, "weighted_validation_mse": value,
                       "validation_mae_n": float(error.mean()), "validation_p95_n": float(torch.quantile(error, .95))}
            history.append(row)
            print(row, flush=True)
            if value < best:
                best, state, best_epoch = value, deepcopy(net.state_dict()), epoch
    net.load_state_dict(state)
    write(output, {"schema": "q-v-nominal_error-sent_error-lags0_10_40ms-finger_id-v1",
                   "mean": mean.tolist(), "scale": scale.tolist(), "weights": export(net),
                   "selected_epoch": best_epoch, "sources": sources, "training_rows": len(x),
                   "validation_rows": len(vx), "privileged_labels_only": True, "input_features": 51})
    write(output.with_suffix(".training.json"), history)


def paired(folder, hand_path, guard_path, workers):
    folder.mkdir(parents=True, exist_ok=True)
    seeds = list(range(53005, 53010))
    protocol = {"seeds": seeds, "fixed_models": {
        str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (hand_path, guard_path)},
        "policy": "original 35a actor5, greedy scheduler; change base seed only"}
    if (folder / "protocol.json").exists() and read(folder / "protocol.json") != protocol:
        raise ValueError("Cannot resume a comparison with different models or seeds")
    write(folder / "protocol.json", protocol)
    def worker(job):
        mode, seed = job
        out = folder / f"{mode}-{seed}"
        if (out / "report.json").exists():
            return read(out / "report.json")
        command = [sys.executable, "-m", "cooking.proprio_cutting", mode, str(out), "--seed", str(seed)]
        if mode == "student":
            command += ["--hand-model", str(hand_path), "--guard-model", str(guard_path)]
        for attempt in range(2):
            if out.exists():
                suffix = 1
                while out.with_name(out.name + f"-interrupted{suffix}").exists(): suffix += 1
                backup = out.with_name(out.name + f"-interrupted{suffix}")
                out.rename(backup)
                if out.with_suffix(".log").exists(): out.with_suffix(".log").rename(backup.with_suffix(".log"))
            with out.with_suffix(".log").open("w") as log:
                try:
                    subprocess.run(command, stdout=log, stderr=log, check=True, timeout=120)
                    break
                except subprocess.TimeoutExpired:
                    if attempt:
                        raise
        r = read(out / "report.json")
        print(mode, seed, {k: r[k] for k in ("cuts", "regrasps", "controller_finished", "success", "reason")}, flush=True)
        return r
    with ThreadPoolExecutor(workers) as pool:
        reports = list(pool.map(worker, [(mode, seed) for seed in seeds for mode in ("original", "student")]))
    write(folder / "summary.json", reports)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("original", "student", "collect", "train-guard", "train-hand", "paired"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=28019)
    parser.add_argument("--hand-model", type=Path, default=CUTTING / "proprio39-data/model.json")
    parser.add_argument("--guard-model", type=Path)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--data", type=Path)
    parser.add_argument("--transfer-weight", type=float, default=6.)
    args = parser.parse_args()
    if args.action == "collect":
        collect(args.output, args.workers)
    elif args.action == "train-guard":
        if not args.data: parser.error("Need --data")
        train_guard(args.data, args.output)
    elif args.action == "train-hand":
        if not args.data: parser.error("Need --data")
        if not np.isfinite(args.transfer_weight) or args.transfer_weight <= 0: parser.error("Positive transfer weight required")
        train_hand(args.data, args.output, args.transfer_weight)
    elif args.action == "paired":
        if not args.guard_model: parser.error("Need --guard-model")
        paired(args.output, args.hand_model, args.guard_model, args.workers)
    else:
        if args.action == "student" and not args.guard_model:
            parser.error("Student needs --guard-model")
        report = run(args.seed, args.output,
                     read(args.hand_model) if args.action == "student" else None,
                     read(args.guard_model) if args.guard_model else None)
        print({k: report[k] for k in ("cuts", "regrasps", "controller_finished", "reason", "checks")}, flush=True)


if __name__ == "__main__":
    main()
