"""Empty calibration and domain-trained load proxy, with unchanged task policy."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import hashlib
from pathlib import Path
import subprocess
import sys

import mujoco as mj
import numpy as np

from .assets import CUTTING, OUTPUTS
from .proprio_calibration import CalibratedResidual, collect_empty_calibration
from .proprio_cutting import observations, contact_audit, run
from .proprio_cutting41 import OptimizedCut, UpdatedURDFCut
from .proprio_regrasp import LoadProxy, history_features, sequence_features, read, write
from .proprio_robustness import ErrorMixin, SPECS, HAND, GUARD, detection_metrics


CALIBRATIONS = CUTTING / 'proprio43-calibration'
DATA = OUTPUTS / 'proprio43-data'
MODEL = CUTTING / 'proprio43-hand.json'


class CalibratedProxy:
    def __init__(self, residual, model):
        if model is not None and model.get('schema') != 'calibrated-torque-residual-q-v-friction-v1':
            raise ValueError('Calibrated force model schema mismatch')
        self.load_observer = residual
        self.network = LoadProxy(model) if model is not None else None
        self.raw = []

    def observe(self, original):
        feature = self.load_observer.features(original)
        self.raw.append(feature.copy())
        return self.network.observe(feature) if self.network is not None else np.zeros(3)


class CalibratedMixin:
    calibration_path = None

    def attach(self, hand_model, guard_model, audit=contact_audit):
        super().attach(hand_model or read(HAND), guard_model, audit)
        self.calibration = read(self.calibration_path)
        self.load_observer = CalibratedResidual(self.dynamics_error.nominal, self.hand.u, self.calibration)
        self.hand_proxy = CalibratedProxy(self.load_observer, hand_model)

    def before_step(self):
        super().before_step()
        model = self.load_observer.model
        self.sensor_before = (self.d.qpos[model.q].copy(), self.d.qvel[model.v].copy(), self.d.ctrl.copy())

    def after_physics_step(self):
        q, v, sent = self.sensor_before
        self.load_observer.observe_transition(q, v, self.d.qvel[self.load_observer.model.v], sent, self.m.opt.timestep)


def calibrated_class(variant, spec, calibration_root=CALIBRATIONS):
    return type('CalibratedCut', (CalibratedMixin, ErrorMixin, OptimizedCut if variant == 'legacy' else UpdatedURDFCut),
                {'error_spec': spec, 'calibration_path': calibration_root / variant / (spec.name + '.json')})


def calibrate(variant, spec, output):
    from .proprio_robustness import robot_class
    r = robot_class(variant, spec)(read(CUTTING / 'ppo35/actor5.json'), None)
    r.attach(read(HAND), read(GUARD))
    result, arrays = collect_empty_calibration(r)
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists(): raise ValueError('Calibration output already exists')
    write(output, result)
    np.savez_compressed(output.with_suffix('.npz'), **arrays)
    return result


def replay(output, variant, spec, source, empty, model=None, calibration_root=CALIBRATIONS):
    """Scripted targets; physical contact labels are never used to choose commands."""
    output.mkdir(parents=True, exist_ok=False)
    signals = np.load(source / 'inputs.npz')
    audit = read(source / 'inputs.audit.json')
    phases = np.array([row[8] for row in audit])[4::5]
    assert len(phases) == len(signals['commands'])
    cfg = read(CUTTING / 'ppo35/actor5.json')
    r = calibrated_class(variant, spec, calibration_root)(cfg, None)
    r.attach(model, read(GUARD))
    m, d = r.m, r.d
    if empty:
        ids = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith('l_')]
        m.geom_contype[ids] = m.geom_conaffinity[ids] = 0
    mj.mj_forward(m, d)
    r.dynamics_error.update_bias()
    rows, original = [], []
    for command, phase in zip(signals['commands'], phases):
        r.targets[:] = command
        r.task.phase = str(phase)
        reference = []
        for _ in range(5):
            d.ctrl[:] = np.clip(command + r.bias_compensation() / m.actuator_gainprm[:, 0], *m.actuator_ctrlrange.T)
            # No task gates or true-force aborts in a scripted data acquisition.
            r.dynamics_error.update_bias()
            rm = r.load_observer.model
            r.sensor_before = (d.qpos[rm.q].copy(), d.qvel[rm.v].copy(), d.ctrl.copy())
            mj.mj_step(m, d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise RuntimeError('Unstable replay')
            r.after_physics_step()
            reference.append(contact_audit(r))
        mj.mj_forward(m, d)
        r.dynamics_error.update_bias()
        raw, guard = observations(r)
        estimate = r.hand_proxy.observe(raw)
        truth = np.mean(reference, axis=0)
        if empty and np.any(truth[:4] != 0):
            raise RuntimeError('Empty fixture contains contact')
        rows.append([d.time, *truth[:3], *estimate])
        original.append(raw)
    rows = np.array(rows)
    np.savez_compressed(output / 'inputs.npz', time_s=rows[:, 0], proprio=original,
                        calibrated_features=np.array(r.hand_proxy.raw), reference_load_n=rows[:, 1:4],
                        estimated_load_n=rows[:, 4:7], phase=phases)
    result = {'variant': variant, 'condition': spec.name, 'empty': empty, 'source': str(source),
              'source_sha256': hashlib.sha256((source / 'inputs.npz').read_bytes()).hexdigest(),
              'targets_sha256': hashlib.sha256(signals['commands'].tobytes()).hexdigest(),
              'duration_s': float(d.time), 'cuts_simulated': False,
              'trajectory_note': 'fixed reference commands; intact food, no MCUT or synthetic cutting drag',
              'detection': detection_metrics(rows[:, 1:4], rows[:, 4:7]) if model is not None else None}
    write(output / 'report.json', result)
    signals.close()
    return result


def full_case(output, variant, spec, seed, model_path=MODEL, audit=contact_audit):
    cls = calibrated_class(variant, spec)
    instances = []
    class Recorded(cls):
        def attach(self, *args):
            super().attach(*args)
            instances.append(self)
    report = run(seed, output, read(model_path), read(GUARD), robot_class=Recorded, audit=audit)
    robot = instances[0]
    np.savez_compressed(output / 'calibrated_features.npz', features=robot.hand_proxy.raw)
    with np.load(output / 'inputs.npz') as x:
        metrics = detection_metrics(x['reference_load_n'], x['estimated_load_n'])
    report.update(variant=variant, condition=spec.name, calibration=robot.calibration,
                  detection=metrics, dynamics=robot.dynamics_error.metadata(),
                  model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
                  hand_proxy_source='43 empty-calibrated domain-trained torque residual')
    write(output / 'report.json', report)
    return report


def acquire(output, workers):
    output.mkdir(parents=True, exist_ok=False)
    jobs = [(variant, s.name) for variant in ('legacy', 'urdf') for s in SPECS]
    write(output / 'protocol.json', {'conditions': jobs, 'train_source': 53001, 'validation_source': 53003,
          'evaluation_sources_excluded': [28019, 53005, 53006, 53007, 53008, 53009],
          'calibration': '8 s independent empty motion, q/v/commands only',
          'task_controller': 'unchanged fixed command replay, no true-force decisions'})
    def worker(job):
        variant, name = job
        command = [sys.executable, '-m', 'cooking.proprio_calibrated43', 'collect-case', str(output),
                   '--variant', variant, '--case', name]
        with (output / f'{variant}-{name}.log').open('w') as log:
            subprocess.run(command, check=True, stdout=log, stderr=log, timeout=300)
        print('collected', variant, name, flush=True)
        return job
    with ThreadPoolExecutor(workers) as pool:
        complete = list(pool.map(worker, jobs))
    write(output / 'completed.json', complete)


def training_arrays(folder):
    groups = {s: [[], [], []] for s in ('train', 'validation')}
    sources = []
    for report in sorted(folder.glob('*/*/*/*/report.json')):
        split = report.parents[3].name
        if split not in groups: raise ValueError('Invalid source split')
        with np.load(report.parent / 'inputs.npz') as d:
            history = sequence_features(d['calibrated_features'])
            x = history.reshape(-1, history.shape[-1])
            y = d['reference_load_n'].reshape(-1, 1)
            phase = np.repeat(d['phase'], 3)
        weight = np.where(y[:, 0] <= .005, 2., 1.)
        weight[np.isin(phase, ('RELEASE_MOVE', 'RESEAT', 'SETTLE', 'HOLD'))] *= 3
        groups[split][0].append(x.astype(np.float32))
        groups[split][1].append(np.clip(y, 0, 4).astype(np.float32))
        groups[split][2].append(weight.astype(np.float32))
        sources.append({'path': str(report.parent), 'split': split})
    return {s: [np.concatenate(v) for v in values] for s, values in groups.items()}, sources


def train(folder, output):
    import torch
    from torch import nn
    from .neural import export
    if output.exists(): raise ValueError('New model output required')
    torch.manual_seed(43)
    torch.set_num_threads(2)
    arrays, sources = training_arrays(folder)
    x, y, w = arrays['train']; vx, vy, vw = arrays['validation']
    mean = x.mean(0); scale = np.maximum(x.std(0), 1e-4)
    x = torch.tensor(np.clip((x - mean) / scale, -10, 10)); y = torch.tensor(y); w = torch.tensor(w[:, None])
    vx = torch.tensor(np.clip((vx - mean) / scale, -10, 10)); vy = torch.tensor(vy); vw = torch.tensor(vw[:, None])
    net = nn.Sequential(nn.Linear(x.shape[1], 64), nn.Tanh(), nn.Linear(64, 32), nn.Tanh(), nn.Linear(32, 1))
    optimizer = torch.optim.Adam(net.parameters(), lr=.001)
    best, state, best_step = float('inf'), None, 0
    log = []
    for step in range(8001):
        index = torch.randint(len(x), (4096,))
        pred = net(x[index])
        loss = (w[index] * (pred - y[index]).square()).mean()
        optimizer.zero_grad(); loss.backward(); optimizer.step()
        if step in (4000, 6500):
            for group in optimizer.param_groups: group['lr'] *= .3
        if step % 250 == 0:
            with torch.no_grad():
                prediction = torch.cat([net(a) for a in vx.split(16000)]).clamp(0, 4)
                error = prediction - vy
                score = float((vw * error.square()).mean())
                empty = vy[:, 0] <= .005
                row = {'step': step, 'weighted_validation_mse': score, 'mae_n': float(error.abs().mean()),
                       'validation_empty_fpr': float((prediction[empty] > .08).float().mean())}
            print(row, flush=True); log.append(row)
            if score < best: best, state, best_step = score, deepcopy(net.state_dict()), step
    net.load_state_dict(state)
    write(output, {'schema': 'calibrated-torque-residual-q-v-friction-v1', 'mean': mean.tolist(),
                   'scale': scale.tolist(), 'weights': export(net), 'sources': sources, 'selected_step': best_step,
                   'train_samples': len(x), 'validation_samples': len(vx), 'contact_truth': 'labels only',
                   'task_policy_changed': False, 'control_gains_changed': False, 'input_features': int(x.shape[1])})
    write(output.with_suffix('.training.json'), log)


def evaluate(output, workers, model_path):
    output.mkdir(parents=True, exist_ok=False)
    jobs = read(CUTTING / 'proprio42-robustness/protocol.json')['jobs']
    files = [model_path, GUARD, Path(__file__), Path(__file__).with_name('proprio_calibration.py'),
             Path(__file__).with_name('proprio_cutting.py'), Path(__file__).with_name('proprio_robustness.py'),
             Path(__file__).with_name('proprio_cutting41.py'), CUTTING / 'ppo35/actor5.json']
    files += sorted(CALIBRATIONS.glob('*/*.json'))
    write(output / 'protocol.json', {'jobs': jobs, 'same_conditions_as': 'proprio42-robustness',
          'frozen_sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
          'calibration_root': str(CALIBRATIONS), 'model': str(model_path), 'policy_contact_truth': False})
    def worker(job):
        kind, variant, case, seed = job
        folder = output / kind / variant / case / str(seed)
        folder.parent.mkdir(parents=True, exist_ok=True)
        command = [sys.executable, '-m', 'cooking.proprio_calibrated43', kind, str(folder),
                   '--variant', variant, '--case', case, '--seed', str(seed), '--model', str(model_path)]
        for attempt in range(2):
            with folder.with_suffix(f'.attempt{attempt}.log').open('w') as log:
                try:
                    subprocess.run(command, check=True, stdout=log, stderr=log, timeout=180)
                    result = read(folder / 'report.json')
                    print(kind, variant, case, seed, result.get('cuts'), result.get('regrasps'), result.get('success'),
                          result.get('reason'), 'FPR', result['detection']['false_positive_rate'], flush=True)
                    return {'job': job, 'path': str(folder), 'infrastructure_ok': True}
                except subprocess.TimeoutExpired:
                    if folder.exists(): folder.rename(folder.with_name(folder.name + f'-timeout{attempt}'))
                except subprocess.CalledProcessError:
                    return {'job': job, 'path': str(folder), 'infrastructure_ok': False}
        return {'job': job, 'path': str(folder), 'infrastructure_ok': False}
    with ThreadPoolExecutor(workers) as pool:
        status = list(pool.map(worker, jobs))
    write(output / 'batch_status.json', status)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['collect', 'collect-case', 'train', 'batch', 'full', 'free'])
    p.add_argument('output', type=Path)
    p.add_argument('--variant', choices=['legacy', 'urdf'], default='legacy')
    p.add_argument('--case', choices=[s.name for s in SPECS], default='nominal')
    p.add_argument('--seed', type=int, default=53006)
    p.add_argument('--workers', type=int, default=3)
    p.add_argument('--data', type=Path, default=DATA)
    p.add_argument('--model', type=Path, default=MODEL)
    a = p.parse_args(); spec = next(s for s in SPECS if s.name == a.case)
    if a.action == 'collect': acquire(a.output, a.workers)
    elif a.action == 'collect-case':
        calibration = CALIBRATIONS / a.variant / (spec.name + '.json')
        if not calibration.exists(): calibrate(a.variant, spec, calibration)
        for split, seed in [('train', 53001), ('validation', 53003)]:
            for empty in (False, True):
                replay(a.output / split / a.variant / spec.name / ('empty' if empty else 'food'),
                       a.variant, spec, CUTTING / 'proprio40-teacher' / f'seed_{seed}', empty)
    elif a.action == 'train': train(a.data, a.output)
    elif a.action == 'batch': evaluate(a.output, a.workers, a.model)
    elif a.action == 'full': full_case(a.output, a.variant, spec, a.seed, a.model)
    else: replay(a.output, a.variant, spec, CUTTING / 'proprio41-evaluation2' / a.variant / 'seed_53006', True, read(a.model))


if __name__ == '__main__': main()
