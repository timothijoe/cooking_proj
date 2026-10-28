"""Independent scoring from saved arrays; no solver or rendering imports."""
from pathlib import Path
import hashlib
import json

import numpy as np


def compatible(a, b):
    while a or b:
        left, right = a % 3, b % 3
        if left and right and left != right:
            return False
        a, b = a//3, b//3
    return True


def components(nodes, weights, sides):
    """Actual transfer-graph connectivity, including uncut bridges.

    Adapted from DexLab cutting_score.grid_components (Apache-2.0), revision
    55303c2e64b0a45e5f56bcc207942667b7ef79ed. See third_party/dexlab/NOTICE.
    """
    parent = np.arange(len(sides))
    def root(p):
        while parent[p] != p:
            parent[p] = parent[parent[p]]
            p = parent[p]
        return p
    def join(p, q):
        parent[root(q)] = root(p)
    groups = {}
    for p, (stencil, stencil_weights) in enumerate(zip(nodes, weights, strict=True)):
        for node, weight in zip(stencil, stencil_weights, strict=True):
            if weight <= 0:
                continue
            group = groups.setdefault(int(node), {})
            code = int(sides[p])
            if code in group:
                join(p, group[code])
            else:
                group[code] = p
    for group in groups.values():
        entries = list(group.items())
        for i, (a, p) in enumerate(entries):
            for b, q in entries[i+1:]:
                if compatible(a, b):
                    join(p, q)
    _, labels, sizes = np.unique([root(p) for p in range(len(sides))],
                                return_inverse=True, return_counts=True)
    return labels, sizes


# Defined before execution. Numerical limits qualify this synthetic task only.
ACCEPTANCE = dict(momentum_residual_ns=1e-8, minimum_det_f=.05,
                  minimum_reaction_n=.001, minimum_piece_fraction=.02,
                  minimum_relative_push_m=.003, maximum_proxy_overlap_radii=1.)


def evaluate(states, trace, metadata, config):
    labels, sizes = components(states['nodes'], states['weights'], states['sides'][-1])
    initial = len(components(states['nodes'], states['weights'], states['sides'][0])[1])
    push_time = 2*(metadata['cuts']-1)+1.3
    start = int(np.argmin(abs(states['time_s']-push_time)))
    groups = [np.flatnonzero(labels == label) for label in range(len(sizes))]
    groups.sort(key=lambda g: float(states['reference'][g, 0].mean()))
    displacement = np.array([states['position'][-1, g].mean(axis=0)-
                             states['position'][start, g].mean(axis=0) for g in groups])
    relative = float(displacement[-1, 0]-displacement[0, 0]) if len(groups) > 1 else 0.
    residual = float(np.linalg.norm(trace['momentum_residual_ns'], axis=1).max()) if trace else None
    reaction = float(np.linalg.norm(trace['material_reaction_n'], axis=1).max()) if trace else 0.
    minimum_det = float(np.linalg.det(states['deformation']).min())
    radius = config['grid_spacing']/4
    overlap = float(trace['maximum_proxy_overlap_m'].max()) if trace else None
    # Native per-step determinant extrema supplement the lower-frequency states.
    if trace:
        minimum_det = min(minimum_det, float(trace['minimum_det_f'].min()))
    checks = {
        'complete': bool(metadata['complete']), 'initially_connected': initial == 1,
        'expected_components': len(sizes) == metadata['cuts']+1,
        'nontrivial_pieces': bool(np.min(sizes)/len(labels) >= ACCEPTANCE['minimum_piece_fraction']),
        'finite_states': bool(all(np.isfinite(states[k]).all() for k in
                                 ('position', 'velocity', 'deformation', 'blade_position'))),
        'positive_jacobians': minimum_det >= ACCEPTANCE['minimum_det_f'],
        'momentum_balance': residual is not None and residual < ACCEPTANCE['momentum_residual_ns'],
        'material_reaction': reaction > ACCEPTANCE['minimum_reaction_n'],
        'bounded_contact_overlap': overlap is not None and overlap < radius*ACCEPTANCE['maximum_proxy_overlap_radii'],
        'contact_driven_separation': relative > ACCEPTANCE['minimum_relative_push_m'],
    }
    history = []
    for cut in range(metadata['cuts']):
        i = int(np.argmin(abs(states['time_s']-(2*cut+1.3))))
        history.append(len(components(states['nodes'], states['weights'], states['sides'][i])[1]))
    checks['progressive_cuts'] = history == list(range(2, metadata['cuts']+2))
    # Every previously assigned nonzero digit must remain unchanged.
    history_ok = True
    for cut in range(metadata['cuts']):
        digits = (states['sides']//3**cut) % 3
        history_ok &= not np.any((digits[:-1] != 0) & (digits[1:] != digits[:-1]))
    checks['persistent_history'] = bool(history_ok)
    return {
        'success': bool(all(checks.values())), 'checks': checks, 'acceptance': ACCEPTANCE,
        'initial_components': initial, 'final_components': len(sizes),
        'component_fractions': (sizes/len(labels)).tolist(), 'progressive_components': history,
        'relative_end_piece_motion_m': relative, 'piece_displacement_m': displacement.tolist(),
        'maximum_momentum_residual_ns': residual, 'maximum_material_reaction_n': reaction,
        'minimum_det_f': minimum_det, 'maximum_proxy_overlap_m': overlap,
        'calibration': 'Synthetic material parameters; no real-food force validation',
    }


def score_directory(directory):
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_text())
    for name in ('states.npz', 'trace.npz'):
        if hashlib.sha256((directory/name).read_bytes()).hexdigest() != manifest['sha256'][name]:
            raise ValueError(f'Artifact hash mismatch: {name}')
    with np.load(directory/'states.npz', allow_pickle=False) as saved:
        states = dict(saved)
    with np.load(directory/'trace.npz', allow_pickle=False) as saved:
        trace = dict(saved)
    return evaluate(states, trace, manifest['task'], manifest['config'])
