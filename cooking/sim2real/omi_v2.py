"""Compare archived OMI B-arm feedback and free-space finger plans in MuJoCo."""
import json

import mujoco as mj
import numpy as np

from cooking.assets import BASELINE, ROOT
from cooking.real import replay, wuji_cycle, wuji_jog
from cooking.real.wuji_mount import FLANGE_FROM_HAND, LEGACY_MOUNT
from cooking.real.resources import POSE, RECORDINGS

BASE = BASELINE / 'omi_v2'
# Empirical reference point in TCP_Link_R coordinates. Offline comparison only.
SDK_POINT_M = np.array([0., 0., .0165])


def compare_arm(snapshot, recordings):
    data = json.loads(snapshot.read_text())
    if (data['arm'], data['frame'], data['pose_unit'], data['calib_mode'],
            data['jacobian_rows']) != ('B', 'sdk_base', 'mm', 'identity', 'v_m_per_rad,w_rad_per_rad'):
        raise ValueError('Unexpected frame or units')
    m = mj.MjModel.from_xml_path(str(ROOT / 'm6lite750/arms/right/mjcf/arm.xml'))
    d = mj.MjData(m)
    tcp = d.body('TCP_Link_R')
    if [m.joint(i).name for i in range(m.nq)] != [f'Joint{i}_R' for i in range(1, 8)]:
        raise ValueError('Unexpected B-arm joint order')

    def fk(q_deg):
        q = np.deg2rad(q_deg)
        if q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError('Expected seven finite angles')
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        r = tcp.xmat.reshape(3, 3).copy()
        return tcp.xpos.copy(), r, tcp.xpos + r @ SDK_POINT_M

    raw, r, point = fk(data['q_deg'])
    target = np.asarray(data['tcp_pose'])
    mj.mj_comPos(m, d)
    j = np.empty((6, 7))
    mj.mj_jac(m, d, j[:3], j[3:], point, tcp.id)
    diff = j - np.asarray(data['jacobian'])
    errors = []
    for path in recordings:
        log = json.loads(path.read_text())
        if 'arm_trace' not in log:
            continue
        if log['mode'] != 'jog' or len(log['arm_trace']) != len(log['samples']):
            raise ValueError(f'Inconsistent trace in {path}')
        for row in log['arm_trace']:
            x, _, y = fk(row['q_deg'])
            errors.append(np.linalg.norm(np.array([x, y])*1000 - row['actual_xyz_mm'], axis=1))
    if not np.isfinite(errors).all():
        raise ValueError('Non-finite position error')
    return dict(snapshot_offset_mm=r.T @ (target[:3, 3] - raw*1000),
                rotation_deg=np.degrees(np.arccos(np.clip((np.trace(r.T @ target[:3, :3])-1)/2, -1, 1))),
                jac_linear_max=np.abs(diff[:3]).max(), jac_angular_max=np.abs(diff[3:]).max(),
                frames=len(errors), raw_and_adjusted_max_mm=np.max(errors, axis=0) if errors else None)


def cycle_preview(q, rotation):
    """Prescribed wrist and joint targets, no contact, feedback or dynamics."""
    # Reproduce V2's palm axes despite the V3 planner's corrected default mount.
    # Only adapt this historical fixture. Never transform raw live feedback.
    palm = rotation @ LEGACY_MOUNT
    paths = wuji_cycle.paths(q, palm @ FLANGE_FROM_HAND.T)
    model = replay.model()
    results = []
    for key in (wuji_jog.INDEX, wuji_jog.PAIR):
        angles = paths[key]
        tips = replay.tips(model, angles)
        travel, lift = np.array([wuji_cycle.profile(k/100) for k in range(len(angles))]).T
        wrist = np.column_stack([np.zeros_like(lift), 1.625*lift, 2.5*travel])
        delta = (tips - tips[0]) @ palm.T + wrist[:, None, :]
        moving = [i-1 for i in wuji_jog.GROUP[key]]
        support = sorted(set(range(3)) - set(moving))
        results.append(dict(button=key, points=len(angles),
                            support_drift_mm=np.linalg.norm(delta[:, support], axis=2).max(),
                            lift_mm=delta[:, moving, 1].max(axis=0),
                            travel_mm=delta[-1, moving, 2]))
    return results


if __name__ == '__main__':
    print(compare_arm(BASE/'workspace_snapshot.json', sorted(RECORDINGS.glob('pair-J-*.json'))))
    with np.load(BASE/'walk_readonly.npz', allow_pickle=False) as snapshot:
        try:
            print('Archived pose', cycle_preview(snapshot['q'], snapshot['r']))
        except ValueError as exc:
            print('Archived pose rejected:', exc)
    # Independent fixture from upstream test_half_steps. Never substitute it for live input.
    q = np.asarray(json.loads(POSE.read_text())['q_rad']).reshape(20)
    r = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
    print('Offline test fixture', cycle_preview(q, r))
