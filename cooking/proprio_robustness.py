"""Frozen 41-series estimator under hand dynamics and compensation mismatch.

Physical perturbations never enter estimator features. A separate, unmodified
model supplies compensation; contact truth is used only by the audit.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import copy
from dataclasses import asdict, dataclass
import hashlib
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .assets import CUTTING
from .proprio_cutting import contact_audit, observations, run
from .proprio_cutting41 import OptimizedCut, UpdatedURDFCut
from .proprio_regrasp import read, write


@dataclass(frozen=True)
class ErrorSpec:
    name: str = "nominal"
    friction_nm: float = 0.
    viscous_nm_s_rad: float = 0.
    mass_scale: float = 1.
    compensation_scale: float = 1.
    flex_bias_nm: float = 0.


SPECS = [ErrorSpec(),
         *[ErrorSpec(f"friction_{n}mNm", friction_nm=n / 1000) for n in (1, 3, 10)],
         ErrorSpec("viscous_003", viscous_nm_s_rad=.003),
         *[ErrorSpec(f"mass_{n}", mass_scale=n / 100) for n in (80, 120, 150)],
         *[ErrorSpec(f"compensation_{n}", compensation_scale=n / 100) for n in (80, 120)],
         ErrorSpec("bias_plus_3mNm", flex_bias_nm=.003),
         ErrorSpec("bias_minus_3mNm", flex_bias_nm=-.003),
         ErrorSpec("combined_mild", friction_nm=.003, viscous_nm_s_rad=.002,
                   mass_scale=1.2, compensation_scale=.8),
         ErrorSpec("combined_high", friction_nm=.01, viscous_nm_s_rad=.004,
                   mass_scale=1.5, compensation_scale=.8, flex_bias_nm=.003)]
SEEDS = [28019, 53005, 53006, 53007, 53008, 53009]
HAND = CUTTING / "proprio41-training/hand.json"
GUARD = CUTTING / "proprio40-teacher/guard.json"


class DynamicsMismatch:
    """Independent nominal rigid-body model plus perturbed physical plant."""
    def __init__(self, robot, spec):
        self.r, self.spec = robot, spec
        m, d = robot.m, robot.d
        self.nominal = copy(m)
        self.nd = mj.MjData(self.nominal)
        self.q = m.jnt_qposadr[m.actuator_trnid[:, 0]].copy()
        self.v = m.jnt_dofadr[m.actuator_trnid[:, 0]].copy()
        self.u = robot.hand.u.copy()
        self.hand_v = robot.hand.v.copy()
        self.flex_u = np.array([u for u in self.u
                               if m.joint(m.actuator_trnid[u, 0]).name.endswith(("mcp_flex", "pip", "dip"))])
        self.bodies = np.array([i for i in range(m.nbody)
                                if m.body(i).name.startswith("l_") and m.body_mass[i] > 0])
        self.expected_mass = m.body_mass[self.bodies].copy() * spec.mass_scale
        self.expected_inertia = m.body_inertia[self.bodies].copy() * spec.mass_scale
        self.expected_friction = m.dof_frictionloss[self.hand_v].copy() + spec.friction_nm
        self.expected_damping = m.dof_damping[self.hand_v].copy() + spec.viscous_nm_s_rad
        self.nominal_hand_mass = float(m.body_mass[self.bodies].sum())
        # Persist physical parameters in XML, since MCUT recompiles after every cut.
        # Explicit inertials also cover the guard, whose mass came from its geom.
        for i, mass, inertia in zip(self.bodies, self.expected_mass, self.expected_inertia):
            if spec.mass_scale == 1.:
                continue
            body = robot.root.find(f".//body[@name='{m.body(i).name}']")
            node = body.find("inertial")
            if node is None:
                node = ET.SubElement(body, "inertial")
            node.attrib.clear()
            node.attrib.update(mass=str(mass), pos=" ".join(map(str, m.body_ipos[i])),
                               quat=" ".join(map(str, m.body_iquat[i])),
                               diaginertia=" ".join(map(str, inertia)))
        for u, friction, damping in zip(self.u, self.expected_friction, self.expected_damping):
            name = m.joint(m.actuator_trnid[u, 0]).name
            node = robot.root.find(f".//joint[@name='{name}']")
            node.set("frictionloss", str(friction))
            node.set("damping", str(damping))
        m.body_mass[self.bodies] = self.expected_mass
        m.body_inertia[self.bodies] = self.expected_inertia
        m.dof_frictionloss[self.hand_v] = self.expected_friction
        m.dof_damping[self.hand_v] = self.expected_damping
        # Recompute constants without resetting the active trajectory state.
        if spec.mass_scale != 1.:
            mj.mj_setConst(m, mj.MjData(m))
        mj.mj_forward(m, d)
        self.checked_models = []
        self.verify_plant()
        self.update_bias()

    def verify_plant(self):
        m = self.r.m
        for actual, expected in ((m.body_mass[self.bodies], self.expected_mass),
                                 (m.body_inertia[self.bodies], self.expected_inertia),
                                 (m.dof_frictionloss[self.hand_v], self.expected_friction),
                                 (m.dof_damping[self.hand_v], self.expected_damping)):
            if not np.allclose(actual, expected, rtol=1e-10, atol=1e-12):
                raise RuntimeError("Dynamics perturbation lost after model rebuild")
        self.checked_models.append({"time_s": self.r.d.time, "hand_mass_kg": float(m.body_mass[self.bodies].sum())})

    def update_bias(self):
        # Robot coordinates occupy independent trees; food/slice coordinates are
        # not inputs to the nominal robot model. No collision pass is necessary.
        m, d = self.nominal, self.nd
        d.qpos[self.q] = self.r.d.qpos[self.q]
        d.qvel[self.v] = self.r.d.qvel[self.v]
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        mj.mj_comVel(m, d)
        mj.mj_rne(m, d, 0, d.qfrc_bias)
        self.bias = d.qfrc_bias[self.v].copy()
        self.bias[self.u] *= self.spec.compensation_scale
        self.bias[self.flex_u] += self.spec.flex_bias_nm

    def metadata(self):
        return {"spec": asdict(self.spec), "nominal_hand_mass_kg": self.nominal_hand_mass,
                "actual_hand_mass_kg": float(self.expected_mass.sum()),
                "scope": "left Hand 2.2: all 20 joints; link masses/inertias incl. guard; other hardware unchanged",
                "compensation": "independent nominal model; gain affects hand bias only; additive bias affects flexion joints",
                "rebuild_checks": self.checked_models}


class ErrorMixin:
    error_spec = ErrorSpec()

    def attach(self, hand_model, guard_model, audit=contact_audit):
        super().attach(hand_model, guard_model, audit)
        self.dynamics_error = DynamicsMismatch(self, self.error_spec)

    def bias_compensation(self):
        return self.dynamics_error.bias

    def before_step(self):
        super().before_step()
        # Cache at the same pre-integration state as the original qfrc_bias.
        self.dynamics_error.update_bias()

    def step(self, steps=5):
        value = super().step(steps)
        # Parent's final mj_forward evaluates the integrated state.
        self.dynamics_error.update_bias()
        return value

    def separate(self):
        super().separate()
        self.dynamics_error.verify_plant()
        self.dynamics_error.update_bias()


def robot_class(variant, spec):
    return type("PerturbedCut", (ErrorMixin, OptimizedCut if variant == "legacy" else UpdatedURDFCut),
                {"error_spec": spec})


def runs(mask):
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return list(zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)))


def detection_metrics(reference, estimated):
    """0.08 N is the existing support threshold; <=0.005 N is the empty band."""
    reference, estimated = np.asarray(reference), np.asarray(estimated)
    empty, contact = reference <= .005, reference > .08
    predicted = estimated > .08
    def rate(mask, denominator):
        return float(np.sum(mask) / np.sum(denominator)) if np.any(denominator) else None
    phantom = empty & predicted
    streaks = [b - a for j in range(reference.shape[1]) for a, b in runs(phantom[:, j])]
    # Event latency uses a persistent (>=30 ms) true onset and three estimated
    # positive samples, within 300 ms; pre-existing positives are reported apart.
    delays, missed, preexisting, events = [], 0, 0, 0
    for j in range(reference.shape[1]):
        for a, b in runs(contact[:, j]):
            if b - a < 3 or a < 3 or np.any(contact[a - 3:a, j]):
                continue
            events += 1
            if predicted[a - 3:a, j].all():
                preexisting += 1
                continue
            candidates = [k for k in range(a, min(b - 2, a + 31)) if predicted[k:k + 3, j].all()]
            if candidates:
                delays.append((candidates[0] + 2 - a) * 10.)
            else:
                missed += 1
    return {"samples_per_finger": len(reference), "empty_samples": int(empty.sum()),
            "contact_samples": int(contact.sum()), "mae_n": float(np.mean(np.abs(estimated - reference))),
            "mean_signed_error_n": float(np.mean(estimated - reference)),
            "false_positive_rate": rate(phantom, empty),
            "false_negative_rate": rate(contact & ~predicted, contact),
            "false_support_rate": rate(empty & (estimated > .38), empty),
            "longest_phantom_ms": int(10 * max(streaks, default=0)),
            "phantom_runs_at_least_50ms": int(sum(n >= 5 for n in streaks)),
            "estimated_peak_n": float(estimated.max()), "reference_peak_10ms_n": float(reference.max()),
            "onset_events": events, "onset_preexisting_positive": preexisting, "onset_missed_300ms": missed,
            "onset_delays_ms": delays}


def analyze_file(path):
    with np.load(path) as x:
        return detection_metrics(x["reference_load_n"], x["estimated_load_n"])


def full_case(output, variant, spec, seed, audit=contact_audit):
    cls = robot_class(variant, spec)
    # Capture plant metadata without putting physical ground truth into features.
    instances = []
    class Recorded(cls):
        def attach(self, *args):
            super().attach(*args)
            instances.append(self)
    report = run(seed, output, read(HAND), read(GUARD), robot_class=Recorded, audit=audit)
    report.update(variant=variant, error_spec=asdict(spec), detection=analyze_file(output / "inputs.npz"),
                  dynamics=instances[0].dynamics_error.metadata())
    write(output / "report.json", report)
    return report


def free_case(output, variant, spec):
    """Fixed nominal commands, no left-hand collisions; estimates cannot stop replay."""
    output.mkdir(parents=True, exist_ok=False)
    source = CUTTING / "proprio41-evaluation2" / variant / "seed_53006"
    signals = np.load(source / "inputs.npz")
    audit = read(source / "inputs.audit.json")
    phases = np.array([row[8] for row in audit])[4::5]
    assert len(phases) == len(signals["commands"])
    cfg = read(CUTTING / "ppo35/actor5.json")
    cfg["seed"] = 53006
    r = robot_class(variant, spec)(cfg, None)
    r.attach(read(HAND), read(GUARD))
    m, d = r.m, r.d
    ids = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("l_")]
    m.geom_contype[ids] = m.geom_conaffinity[ids] = 0
    mj.mj_forward(m, d)
    r.dynamics_error.update_bias()
    rows, raw, guard_raw, torques, phases_done = [], [], [], [], []
    failure = None
    for command, phase in zip(signals["commands"], phases):
        r.targets[:] = command
        r.task.phase = str(phase)
        references = []
        for _ in range(5):
            d.ctrl[:] = np.clip(command + r.bias_compensation() / m.actuator_gainprm[:, 0], *m.actuator_ctrlrange.T)
            r.dynamics_error.update_bias()
            mj.mj_step(m, d)
            references.append(contact_audit(r))
        mj.mj_forward(m, d)
        r.dynamics_error.update_bias()
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            failure = "Unstable free replay"
            break
        fingers, guard = observations(r)
        estimate = r.hand_proxy.observe(fingers)
        guard_estimate = r.guard_proxy.observe(guard)
        reference = np.mean(references, axis=0)
        # Collision masks, not these labels, establish the intervention.
        if np.any(np.abs(reference[:4]) > 1e-9):
            raise RuntimeError("Free-hand reference is not zero")
        rows.append([d.time, *reference[:3], *estimate, guard_estimate])
        raw.append(fingers)
        guard_raw.append(guard)
        torques.append(d.qfrc_actuator[r.hand.v].copy())
        phases_done.append(phase)
    rows = np.array(rows)
    np.savez_compressed(output / "inputs.npz", time_s=rows[:, 0], reference_load_n=rows[:, 1:4],
                        estimated_load_n=rows[:, 4:7], estimated_guard_n=rows[:, 7], proprio=raw,
                        guard_proprio=guard_raw, actuator_torque_audit_nm=torques, phase=phases_done)
    report = {"variant": variant, "error_spec": asdict(spec), "kind": "free_command_replay",
              "base_seed": 53006, "source": str(source), "completed": failure is None,
              "reason": failure, "duration_s": float(d.time), "detection": analyze_file(output / "inputs.npz"),
              "dynamics": r.dynamics_error.metadata(), "no_left_hand_collisions": True,
              "targets_sha256": hashlib.sha256(signals["commands"].tobytes()).hexdigest(),
              "phase_used": "recorded controller phase, routes frozen estimators; not contact truth",
              "guard_estimate_peak_n": float(rows[:, 7].max())}
    write(output / "report.json", report)
    signals.close()
    return report


def batch(output, workers):
    output.mkdir(parents=True, exist_ok=False)
    jobs = []
    for variant in ("legacy", "urdf"):
        for spec in SPECS:
            seeds = SEEDS if spec.name in ("nominal", "combined_mild", "combined_high") else [53006]
            jobs += [("full", variant, spec.name, seed) for seed in seeds]
            jobs += [("free", variant, spec.name, 53006)]
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in (HAND, GUARD, CUTTING / "proprio40-teacher/hand.json", Path(__file__),
                        Path(__file__).with_name("proprio_cutting.py"), Path(__file__).with_name("proprio_cutting41.py"))}
    write(output / "protocol.json", {"specs": [asdict(s) for s in SPECS], "jobs": jobs,
          "frozen_files_sha256": hashes, "retrained": False, "thresholds_changed": False,
          "reference_contact_n": .08, "reference_empty_n": .005, "predicted_contact_n": .08,
          "predicted_support_n": .38, "sample_period_s": .01,
          "scope": "hand dynamics only, no sensor noise/latency or geometric calibration error",
          "free_replay": "identical original 53006 nominal targets; all left-hand collisions disabled; no force-based abort",
          "ranges": "synthetic sensitivity tests, not measured hardware tolerances",
          "design": "one-factor screen at 53006 in both models; nominal and combined cases on all six regression seeds"})
    def worker(job):
        kind, variant, case, seed = job
        folder = output / kind / variant / case / str(seed)
        folder.parent.mkdir(parents=True, exist_ok=True)
        command = [sys.executable, "-m", "cooking.proprio_robustness", kind, str(folder),
                   "--variant", variant, "--case", case, "--seed", str(seed)]
        for attempt in range(2):
            with folder.with_suffix(f".attempt{attempt}.log").open("w") as log:
                try:
                    subprocess.run(command, check=True, stdout=log, stderr=log, timeout=180)
                    report = read(folder / "report.json")
                    print(kind, variant, case, seed, {k: report.get(k) for k in ("cuts", "regrasps", "success", "reason")},
                          "FPR", report["detection"]["false_positive_rate"], flush=True)
                    return {"job": job, "path": str(folder), "infrastructure_ok": True}
                except subprocess.TimeoutExpired:
                    if folder.exists(): folder.rename(folder.with_name(folder.name + f"-timeout{attempt}"))
                except subprocess.CalledProcessError:
                    return {"job": job, "path": str(folder), "infrastructure_ok": False, "reason": "worker failure; inspect log"}
        return {"job": job, "path": str(folder), "infrastructure_ok": False, "reason": "two timeouts"}
    with ThreadPoolExecutor(workers) as pool:
        status = list(pool.map(worker, jobs))
    write(output / "batch_status.json", status)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("batch", "full", "free"))
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--case", choices=[s.name for s in SPECS], default="nominal")
    p.add_argument("--variant", choices=("legacy", "urdf"), default="legacy")
    p.add_argument("--seed", type=int, default=53006)
    args = p.parse_args()
    spec = next(s for s in SPECS if s.name == args.case)
    if args.action == "batch": batch(args.output, args.workers)
    elif args.action == "full": full_case(args.output, args.variant, spec, args.seed)
    else: free_case(args.output, args.variant, spec)


if __name__ == "__main__":
    main()
