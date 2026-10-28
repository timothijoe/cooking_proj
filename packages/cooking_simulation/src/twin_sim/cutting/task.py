"""Finite guided-knife cutting task; commands never prescribe material motion."""
import time

import numpy as np

from twin_sim.cutting.core import CutConfig, CuttingSimulation
from twin_sim.cutting.geometry import material_points


def make_material(food='potato', *, grid_spacing=.0075, force_limit=10.):
    """Synthetic soft-food parameters, not measured potato/banana constants."""
    if food not in ('potato', 'banana', 'block'):
        raise ValueError('food must be potato, banana or block')
    size = (.09, .045, .03) if food != 'banana' else (.12, .06, .03)
    config = CutConfig(size=size, shape='banana' if food == 'banana' else 'block',
                       grid_spacing=grid_spacing, dt=.00025,
                       blade_half_size=(.0005, .04, .02), blade_bevel_height=.005,
                       drive_force_limit=force_limit)
    points = material_points(config.size, config.grid_spacing, config.shape)
    if food == 'potato':
        center = np.array([0., 0., size[2]/2])
        radii = np.array(size)/2
        points = points[np.sum(((points-center)/radii)**2, axis=1) <= 1.]
    if len(points) > 4000:
        raise ValueError('This CPU task is bounded to 4000 material points')
    return CuttingSimulation(config, reference_points=points)


def knife_target(t, planes, top, mode='full', push=True):
    """Two-second plunges; the last cut continues into a knife-face push.

    Push is applied by blade/material contact only. No material velocity probe,
    fragment placement, prescribed cut surface or image-space offset is used.
    """
    if mode not in ('full', 'partial', 'uncut', 'no-fracture'):
        raise ValueError('Unknown cutting mode')
    cut = min(int(t // 2), len(planes)-1)
    local = t-2*cut
    last = cut == len(planes)-1
    bottom = .014 if mode == 'partial' else -.004
    x = planes[cut]
    if mode == 'uncut':
        return np.array([x, 0., top]), cut, False, 'HOVER'
    if last and local >= 1.3:
        # Clear the board while remaining in the kerf; then push the right end.
        x += np.interp(local, [1.3, 1.5, 2.7, 3.3], [0., 0., .015 if push else 0.,
                                                     .015 if push else 0.])
        z = np.interp(local, [1.3, 1.5, 2.7, 3.3, 4.],
                      [bottom, .003, .003, top, top])
        return np.array([x, 0., z]), cut, False, 'PUSH' if local < 2.7 else 'WITHDRAW'
    z = np.interp(local, [0., .4, 1.1, 1.3, 1.8, 2.],
                  [top, top, bottom, bottom, top, top])
    return np.array([x, 0., z]), cut, mode != 'no-fracture' and .4 <= local < 1.3, (
        'CUT' if .4 <= local < 1.3 else 'POSITION')


def run_cutting(food='potato', *, cuts=2, mode='full', force_limit=10., push=True,
                sample_dt=.02, max_wall_s=600., on_frame=None):
    """Return raw states and every physics-step impulse for independent scoring.

    At most 3 cuts, 8 simulated seconds and 600 wall seconds. The timer includes
    first-run JIT compilation. Failure returns the completed prefix as evidence.
    """
    if cuts not in (1, 2, 3):
        raise ValueError('cuts must be 1, 2 or 3')
    if not np.isfinite(max_wall_s) or not 0 < max_wall_s <= 600:
        raise ValueError('max_wall_s must be in (0, 600]')
    sim = make_material(food, force_limit=force_limit)
    planes = np.linspace(-sim.config.size[0]/4, sim.config.size[0]/4, cuts) if cuts > 1 else np.array([0.])
    top = sim.config.size[2]+.012
    sim.blade_x[:] = [planes[0], 0., top+sim.half_size[2]]
    duration = 2*(cuts-1)+4.
    stride = max(1, round(sample_dt/sim.config.dt))
    trace, states = [], {key: [] for key in ('position', 'velocity', 'deformation', 'sides',
                                             'damage', 'time_s', 'blade_position', 'phase')}
    def snapshot(t, phase):
        for key, value in [('position', sim.x), ('velocity', sim.velocity),
                           ('deformation', sim.deformation), ('sides', sim.sides),
                           ('damage', sim.damage), ('blade_position', sim.blade_x)]:
            states[key].append(value.copy())
        states['time_s'].append(t)
        states['phase'].append(phase)
        if on_frame is not None:
            on_frame(sim)
    snapshot(0., 'INITIAL')
    started = time.monotonic()
    error = ''
    try:
        for step in range(round(duration/sim.config.dt)):
            if time.monotonic()-started > max_wall_s:
                raise TimeoutError('Cutting task wall-time budget exhausted')
            target, cut, active, phase = knife_target(step*sim.config.dt, planes, top, mode, push)
            observed = sim.step(target, cutting=active, cut_index=cut)
            observed.update(cut_index=cut, cutting_active=active)
            trace.append(observed)
            if (step+1) % stride == 0:
                snapshot(observed['time_s'], phase)
    except (ValueError, FloatingPointError, TimeoutError) as exc:
        error = str(exc)
    if states['time_s'][-1] != sim.step_count*sim.config.dt:
        snapshot(sim.step_count*sim.config.dt, 'FAILED' if error else phase)
    arrays = {key: np.asarray(value) for key, value in states.items()}
    arrays.update(reference=sim.reference, nodes=sim.nodes, weights=sim.weights)
    telemetry = {key: np.asarray([row[key] for row in trace]) for key in trace[0]} if trace else {}
    return sim, arrays, telemetry, {
        'food': food, 'mode': mode, 'cuts': cuts, 'push': push, 'error': error,
        'complete': not error, 'duration_s': duration, 'wall_time_s': time.monotonic()-started,
        'planned_planes_m': planes.tolist(), 'material_model': 'DexLab CPU TLMPM, synthetic soft food',
        'tool_model': 'force-limited dynamically translating guided blade; fixed attitude',
    }
