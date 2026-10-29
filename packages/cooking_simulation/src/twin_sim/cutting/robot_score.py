"""Recompute mechanical evidence from saved arrays, without a physics runtime."""
import hashlib
import json
from pathlib import Path

import numpy as np

from twin_sim.cutting.score import components


def score_robot_slicing(directory):
    out = Path(directory)
    manifest = json.loads((out/'manifest.json').read_text())
    for name, expected in manifest.get('sha256', {}).items():
        if hashlib.sha256((out/name).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Artifact hash mismatch: {name}')
    with np.load(out/'states.npz', allow_pickle=False) as f:
        s = dict(f)
    with np.load(out/'trace.npz', allow_pickle=False) as f:
        t = dict(f)
    counts = [len(components(s['nodes'], s['weights'], codes)[1]) for codes in s['sides']]
    labels, sizes = components(s['nodes'], s['weights'], s['sides'][-1])
    push = np.flatnonzero(s['phase'] == 'PUSH')
    begin = int(push[0]) if len(push) else len(s['time_s'])-1
    displacement = np.array([s['position'][-1, labels == i].mean(axis=0)-
                             s['position'][begin, labels == i].mean(axis=0)
                             for i in range(len(sizes))])
    digits_persist = True
    for cut in range(manifest['cuts']):
        digits = (s['sides']//3**cut) % 3
        digits_persist &= not np.any((digits[:-1] != 0) & (digits[1:] != digits[:-1]))
    minimum_det = float(np.linalg.det(s['deformation']).min())
    finite = all(np.isfinite(s[k]).all() for k in ('qpos', 'position', 'velocity', 'deformation'))
    checks = dict(initially_connected=counts[0] == 1,
        expected_components=len(sizes) == manifest['cuts']+1,
        progressive_pieces=all(n in counts for n in range(1, manifest['cuts']+2)),
        persistent_cuts=bool(digits_persist), nontrivial_pieces=bool(sizes.min()/len(labels) > .03),
        finite_states=bool(finite), positive_deformation=minimum_det > .05,
        material_contact=bool(np.max(t['knife_load_n'], initial=0.) > .01),
        contact_driven_separation=bool(np.ptp(displacement[:, 0]) > .003),
        completed=str(s['phase'][-1]) == 'COMPLETE')
    # Native every-step logs distinguish a displayed robot from a loaded one.
    if 'robot_impulse_ns' in t:
        pair_residual = t['material_impulse_ns']+t['robot_impulse_ns']+t['board_impulse_ns']
        checks.update(interface_balance=bool(np.max(abs(t['interface_residual']), initial=0.) < 1e-9),
            paired_impulses=bool(np.max(abs(pair_residual), initial=0.) < 1e-9),
            material_momentum=bool(np.max(abs(t['momentum_residual_ns']), initial=0.) < 1e-8),
            reaction_applied_to_robot=bool(np.max(abs(t['qfrc_applied_nm']), initial=0.) > .001))
    if 'right_dof_ids' in manifest:
        checks['knife_reaction_applied_to_right_arm'] = bool(np.max(
            abs(t['qfrc_applied_nm'][:, manifest['right_dof_ids']]), initial=0.) > .001
        ) if len(t['time_s']) else False
    if 'minimum_det_f' in t:
        checks['positive_deformation_every_step'] = bool(np.min(t['minimum_det_f'], initial=1.) > .05)
        checks['bounded_contact_overlap'] = bool(np.max(t['maximum_overlap_m'], initial=0.) <
                                                 manifest['config']['grid_spacing']/4)
        checks['finite_efforts'] = bool(np.max(t['effort_utilization'], initial=0.) <= 1.00001)
    result = dict(success=bool(all(checks.values())), checks=checks,
        component_history=list(dict.fromkeys(counts)), component_fractions=(sizes/len(labels)).tolist(),
        relative_piece_motion_m=float(np.ptp(displacement[:, 0])), minimum_saved_det_f=minimum_det,
        peak_saved_knife_load_n=float(np.max(t['knife_load_n'], initial=0.)))
    (out/'independent_score.json').write_text(json.dumps(result, indent=2))
    return result
