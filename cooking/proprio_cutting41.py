"""Conservative no-contact-truth cutting: CAD/FK contact state and gentle reseating."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, replace
import hashlib
from pathlib import Path
import subprocess
import sys

import numpy as np

from .assets import OUTPUTS
from .proprio_cutting import ProprioCut, GuardProxy, run
from .coordination import Adaptive
from .proprio_regrasp import ProprioRegrasp, LoadProxy, read, write

class GentleRegrasp(ProprioRegrasp):
    def hold_xy(self, anchor, gain=.12):
        super().hold_xy(anchor, gain=gain)

    def regulate(self):
        self.tips[:, 2] += np.clip((self.loads - .55) * .00014, -.00010, .00010)

    def prepare_liftoff(self, anchor):
        # Meet the existing 6-degree constraint through proprioceptive pose
        # correction; never relax it or use contact truth to decide readiness.
        for _ in range(24):
            angles = self.r.profile_angles()
            if np.max(np.abs(angles)) <= 6:
                return
            angle = angles.ravel()[np.argmax(np.abs(angles))]
            dy = .00004 * np.sign(angle)
            self.retreat += dy
            self.pos[1] += dy
            self.hold_xy(anchor)
            self.regulate()
            self.tick()
            yield self.phase
        yield from super().prepare_liftoff(anchor)

    def move(self, **kwargs):
        original = self.retreat
        try:
            yield from super().move(**kwargs)
        finally:
            self.retreat = original

class GeometricContact:
    """Contact existence estimate from encoder FK and calibrated robot CAD."""
    def __init__(self):
        self.contact, self.confirm = False, 0

    def observe(self, feature):
        gap_mm, overlap_x_cm, overlap_z_2cm = feature
        enter = gap_mm <= -.015 and overlap_x_cm > .1 and overlap_z_2cm > .1
        leave = gap_mm >= .03 or overlap_x_cm <= 0 or overlap_z_2cm <= 0
        change = leave if self.contact else enter
        self.confirm = self.confirm + 1 if change else 0
        if self.confirm >= (3 if self.contact else 2):
            self.contact, self.confirm = not self.contact, 0
        return self.contact


class PhaseLoadProxy:
    """Both causal estimators run continuously; route by the controller's own phase."""
    def __init__(self, loaded_model, transfer_model, phase):
        self.loaded = LoadProxy(loaded_model)
        self.transfer = LoadProxy(transfer_model)
        self.phase = phase
        self.blend = 0.

    def observe(self, raw):
        loaded, transfer = self.loaded.observe(raw), self.transfer.observe(raw)
        desired = float(self.phase() in ('RELEASE_MOVE', 'RESEAT', 'SETTLE', 'HOLD'))
        self.blend += float(np.clip(desired - self.blend, -.2, .2))
        return (1 - self.blend) * loaded + self.blend * transfer

class OptimizedCut(ProprioCut):
    def attach(self, hand_model, guard_model, audit=None):
        from .proprio_cutting import contact_audit
        super().attach(hand_model, guard_model, contact_audit if audit is None else audit)
        self.task.__class__ = GentleRegrasp
        self.hand_proxy = PhaseLoadProxy(read(OUTPUTS / 'proprio40-teacher/hand.json'), hand_model, lambda: self.task.phase)
        self.guard_proxy = GuardProxy({**guard_model, "zero_threshold_n": 0.})
        self.geometric_contact = GeometricContact()
        self.guard_flags = []
        self.contact_history = []

    def next_cut(self):
        super().next_cut()
        if len(self.events) % 3 == 0:
            self.task.transfer_profile = replace(self.task.transfer_profile, steps=22, lift_mm=12., landing_mm=2.)
            self.loaded_retreat_steps = max(self.loaded_retreat_steps, 60)
            self.plan[-1]["transfer"] = asdict(self.task.transfer_profile)
            self.plan[-1]["wrist"] = self.loaded_retreat_steps

    def guard_detected(self):
        return self.geometric_contact.contact

    def begin_contact_recording(self):
        super().begin_contact_recording()
        self.guard_flags.clear()

    def descent_contacts(self):
        flags = np.array(self.guard_flags, bool)
        if len(flags) != len(self.samples):
            raise RuntimeError("Guard contact and force histories are misaligned")
        return flags

    def step(self, steps=5):
        loads = super().step(steps)
        geometry = contact_geometry(self.d, self.shield, self.blade, self.guard_points, self.blade_points)
        self.geometric_contact.observe(geometry)
        if self.section is not None:
            self.guard_flags.append(self.geometric_contact.contact)
        self.contact_history.append([self.d.time, self.geometric_contact.contact, *geometry])
        return loads

class UpdatedURDFCut(OptimizedCut):
    def build(self, models, *, height, dual):
        from .cutting.setup750 import scene750, axes, quat
        from .scene import compile_scene
        # URDF does not define reflected motor armature. Keep the established
        # actuator calibration to isolate the URDF import from motor changes.
        self.root = scene750(height, hand_model="urdf", factory_armature=False)
        guard = self.root.find(".//body[@name='l_finger_guard']")
        guard.set("quat", quat(axes([90 + self.tilt, 0, 0])))
        self.root.find(".//geom[@name='shield']").attrib.update(
            priority="1", friction=".08 .0001 .00001", solref=".012 1", solimp=".4 .8 .0005")
        return compile_scene(self.root)


class OptimizedTeacher(Adaptive):
    def __init__(self, cfg, seed):
        super().__init__(cfg, seed)
        self.task.__class__ = GentleRegrasp

    def next_cut(self):
        super().next_cut()
        if len(self.events) % 3 == 0:
            self.task.transfer_profile = replace(self.task.transfer_profile, steps=22, lift_mm=12., landing_mm=2.)
            self.loaded_retreat_steps = max(self.loaded_retreat_steps, 45)
            self.plan[-1]['transfer'] = asdict(self.task.transfer_profile)
            self.plan[-1]['wrist'] = self.loaded_retreat_steps


class UpdatedURDFTeacher(OptimizedTeacher):
    build = UpdatedURDFCut.build

def contact_geometry(data, shield, blade, shield_vertices, blade_vertices):
    """Signed CAD gaps from robot FK, never simulator contact records."""
    s = shield_vertices @ data.geom_xmat[shield].reshape(3, 3).T + data.geom_xpos[shield]
    b = blade_vertices @ data.geom_xmat[blade].reshape(3, 3).T + data.geom_xpos[blade]
    overlap = np.minimum(s.max(0), b.max(0)) - np.maximum(s.min(0), b.min(0))
    gap = s[:, 1].min() - b[:, 1].max()
    # Keep submillimetre contact geometry numerically visible instead of
    # normalizing it by the centimetres of free approach travel.
    return np.array([np.clip(gap / .001, -1, 1), np.clip(overlap[0] / .01, -1, 1),
                     np.clip(overlap[2] / .02, -1, 1)])


SETTINGS = {"transfer_steps": 22, "lift_mm": 12., "landing_mm": 2., "loaded_retreat_min_steps": 60,
            "regulate_gain_m_n": .00014, "regulate_limit_m": .0001,
            "xy_gain_multiplier": 1., "xy_step_limit_m": .00004, "phase_estimator_blend_steps": 5, "liftoff_alignment_deg": 6, "alignment_max_steps": 24, "alignment_step_m": .00004,
            "contact_enter_gap_mm": -.015, "contact_leave_gap_mm": .03,
            "contact_enter_samples": 2, "contact_leave_samples": 3}


def run_variant(seed, output, variant, hand_path, guard_path, audit=None):
    from .proprio_cutting import contact_audit
    cls = OptimizedCut if variant == "legacy" else UpdatedURDFCut
    result = run(seed, output, read(hand_path), read(guard_path),
                 audit=contact_audit if audit is None else audit, robot_class=cls)
    result.update(model_variant=variant, optimized_settings=SETTINGS,
                  guard_presence="robot encoder FK + calibrated CAD; no simulator contact records",
                  guard_force="frozen 40-series proprioceptive network",
                  reflected_inertia="existing calibrated armature retained in both final variants")
    write(output / 'report.json', result)
    return result


def batch(output, hand_path, guard_path, workers):
    output.mkdir(parents=True, exist_ok=False)
    seeds = [28019, 53005, 53006, 53007, 53008, 53009]
    write(output / 'protocol.json', {'seeds': seeds, 'settings': SETTINGS,
          'models': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (hand_path, guard_path)},
          'variants': ['legacy', 'urdf'], 'historical_comparison': 'proprio40-paired, identical seed set'})
    def worker(job):
        variant, seed = job
        folder = output / variant / str(seed)
        folder.parent.mkdir(exist_ok=True)
        command = [sys.executable, '-m', 'cooking.proprio_cutting41', 'run', str(folder),
                   '--model-variant', variant, '--seed', str(seed), '--hand-model', str(hand_path), '--guard-model', str(guard_path)]
        for attempt in range(2):
            with folder.with_suffix(f'.attempt{attempt}.log').open('w') as log:
                try:
                    subprocess.run(command, stdout=log, stderr=log, check=True, timeout=120)
                    break
                except subprocess.TimeoutExpired:
                    folder.rename(folder.with_name(folder.name + f'-timeout{attempt}'))
                    if attempt: raise
        result = read(folder / 'report.json')
        print(variant, seed, {k: result[k] for k in ('controller_finished','success','cuts','regrasps','reason','true_finger_peak_n')}, flush=True)
        return result
    with ThreadPoolExecutor(workers) as pool:
        results = list(pool.map(worker, [(v, s) for s in seeds for v in ('legacy', 'urdf')]))
    write(output / 'summary.json', results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('run', 'batch', 'teacher'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--seed', type=int, default=28019)
    parser.add_argument('--model-variant', choices=('legacy', 'urdf'), default='legacy')
    parser.add_argument('--hand-model', type=Path, default=OUTPUTS / 'proprio41-training/hand.json')
    parser.add_argument('--guard-model', type=Path, default=OUTPUTS / 'proprio40-teacher/guard.json')
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    if args.action == 'batch':
        batch(args.output, args.hand_model, args.guard_model, args.workers)
    elif args.action == 'teacher':
        cls = OptimizedTeacher if args.model_variant == 'legacy' else UpdatedURDFTeacher
        r = run(args.seed, args.output, reference_class=cls)
        print(r['controller_finished'], r['cuts'], r['reason'], flush=True)
    else:
        r = run_variant(args.seed, args.output, args.model_variant, args.hand_model, args.guard_model)
        print({k: r[k] for k in ('controller_finished','success','cuts','regrasps','reason','checks')}, flush=True)


if __name__ == '__main__': main()
