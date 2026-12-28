"""Read the common fields of archived wrist/hand logs, including interrupted runs."""
import json
import numpy as np

from .resources import RECORDINGS, RESULTS


def summarize(path):
    data = json.loads(path.read_text())
    samples = data['samples']
    # Newer records append diagnostics. Only the first six fields are shared.
    # J logs use a nullable button code in place of the A/B stage.
    jog = data['mode'] == 'jog'
    state = np.asarray([[row[0], -1 if jog and row[1] is None else row[1], *row[2:4]]
                        for row in samples], dtype=float)
    joints = np.asarray([row[4:6] for row in samples], dtype=float)
    if (not samples or state.shape != (len(samples), 4)
            or joints.shape != (len(samples), 2, 20)
            or not np.isfinite(state).all() or not np.isfinite(joints).all()):
        raise ValueError(f'Invalid samples in {path}')
    time, stage, actual, ref = state.T
    return dict(file=path.name, mode=data['mode'], axis=data['axis'],
                requested_steps=data.get('steps'), step_mm=data.get('wrist_step_mm'),
                samples=len(samples), duration_s=float(time[-1]-time[0]),
                last_stage=None if jog else int(stage[-1]),
                last_button=samples[-1][1] if jog else None, final_mm=float(actual[-1]),
                final_reference_mm=float(ref[-1]),
                max_tracking_error_mm=float(np.max(abs(actual-ref))),
                max_active_joint_error_rad=float(np.max(abs(
                    joints[:, 0, 4:16]-joints[:, 1, 4:16]))))


if __name__ == '__main__':
    rows = [summarize(p) for p in sorted(RECORDINGS.glob('pair-*.json'))]
    if not rows:
        raise SystemExit(f'No recordings in {RECORDINGS}')
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS/'pair_summary.json').write_text(json.dumps(rows, indent=2) + '\n')
    for row in rows:
        print(row['file'], row['samples'], round(row['final_mm'], 3))
