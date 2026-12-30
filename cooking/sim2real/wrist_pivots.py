"""Compare two fixed rotation centres using simulated Xbox input and offline 7-axis IK."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.real.gamepad_control import ABS_HAT0X, ABS_X, ABS_Y, Mapping
from cooking.sim2real.wrist_frames import HZ, TILT, HAND_AXES, axes_for, pitch, scene, solve

# Axes are latched in the initial horizontal wrist frame.
ACTIONS = (('pitch', ABS_Y, -1), ('roll', ABS_X, 1), ('yaw', ABS_HAT0X, -1))
CENTRES = ('wrist', 'tip')
ANGLE = 10
PAD = Mapping(hz=10, rotation_rad_s=np.radians(10.))


def target(wrist, orientation, pivot, rotation):
    """Keep pivot stationary in world coordinates while rotating the hand."""
    return pivot + rotation @ (wrist - pivot), rotation @ orientation


def rotations(key, sign):
    """10 Hz full deflection, interpolated at 200 Hz. Out, across, back to neutral."""
    angular = PAD.action({key: sign})[3:]
    step = np.linalg.norm(angular)
    count = round(ANGLE / np.degrees(step))
    return angular / step, np.interp(np.arange(4*count*HZ//10+1)*10/HZ,
                                    [0, count, 3*count, 4*count],
                                    [0., 1., -1., 0.])*count*np.degrees(step)


def initial(m, d):
    mount = d.body('r_mount')
    base = d.body('Base_R').xmat.reshape(3, 3)
    wrist = mount.xpos.copy()
    palm = mount.xmat.reshape(3, 3).copy()
    left = axes_for('horizontal', base, palm)[:, 1]
    pivot = wrist + .100 * (palm @ HAND_AXES[:, 0])
    for u in np.linspace(0., 1., HZ+1):
        rot = pitch(left, TILT*u*u*(3.-2.*u))
        solve(m, d, *target(wrist, palm, pivot, rot))
    mj.mj_forward(m, d)
    return axes_for('horizontal', base, mount.xmat.reshape(3, 3))


def geometry(m, d):
    """Track the same material point on the original distal fingertip collision surface."""
    vertices = []
    labels = []
    right = {m.body('Base_R').id}
    for b in range(1, m.nbody):
        if m.body_parentid[b] in right:
            right.add(b)
    geoms = {i for i, b in enumerate(m.geom_bodyid) if b in right}
    for i in sorted(geoms):
        name = m.body(m.geom_bodyid[i]).name
        if not (name.startswith('r_') and m.geom_contype[i] and
                m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH):
            continue
        j = m.geom_dataid[i]
        a = m.mesh_vertadr[j]
        v = m.mesh_vert[a:a+m.mesh_vertnum[j]]
        vertices.append(v @ d.geom(i).xmat.reshape(3, 3).T + d.geom(i).xpos)
        labels.extend([name]*len(v))
    v = np.vstack(vertices)
    middle = np.isin(labels, ['r_middle_finger_distal', 'r_middle_finger_tip_sensor_frame'])
    tip = v[middle][v[middle, 2].argmin()]
    mount = d.body('r_mount')
    return geoms, (v-mount.xpos) @ mount.xmat.reshape(3, 3), middle, tip


def replay(out):
    m, d = scene()
    frame = initial(m, d)
    q0 = d.qpos.copy()
    mount = d.body('r_mount')
    wrist = mount.xpos.copy()
    palm = mount.xmat.reshape(3, 3).copy()
    geoms, local, middle, tip = geometry(m, d)
    distal = d.body('r_middle_finger_distal')
    attached = distal.xmat.reshape(3, 3).T @ (tip-distal.xpos)
    level = np.max(d.flexvert_xpos[:, 2]) + m.flex_radius[0]
    stats = {}
    samples = []
    attitudes = []
    for name, key, sign in ACTIONS:
        unit, angles = rotations(key, sign)
        axis = frame @ unit
        pairs, poses = [], []
        for idx, pivot in enumerate([wrist, tip]):
            d.qpos[:] = q0
            rows, matrices = [], []
            for angle in angles:
                turn = pitch(axis, angle)
                solve(m, d, *target(wrist, palm, pivot, turn))
                mj.mj_forward(m, d)
                if any(int(g) in geoms for c in d.contact for g in c.geom):
                    raise RuntimeError(f'Right side contact at {name}, {angle}, {idx}')
                tracked = distal.xpos + distal.xmat.reshape(3, 3) @ attached
                mat = mount.xmat.reshape(3, 3)
                heights = (local @ mat[2] + mount.xpos[2] - level)*1000
                rows.append(np.r_[d.qpos[:7], angle, mount.xpos*1000, tracked*1000,
                                  heights.min(), heights[middle].min()])
                matrices.append(mat.copy())
            run = np.array(rows)
            xyz = run[:, 8:14].reshape(-1, 2, 3)
            delta = xyz - xyz[:1]
            distance = np.linalg.norm(delta, axis=2)
            np.testing.assert_allclose(xyz[0], 1000*np.array([wrist, tip]), atol=1e-6)
            np.testing.assert_allclose(distance[:, idx], 0, atol=1e-5)
            np.testing.assert_allclose(distance[-1], 0, atol=1e-5)
            radius = np.linalg.norm(np.cross(tip-wrist, axis))*1000
            np.testing.assert_allclose(distance[:, 1-idx],
                                       2*radius*np.sin(np.radians(abs(angles))/2), atol=1e-5)
            np.testing.assert_array_equal(q0[7:], d.qpos[7:])
            rec = dict(max_travel_from_start_mm=distance.max(axis=0).tolist(),
                       positive_10deg_z_change_mm=delta[HZ, :, 2].tolist(),
                       negative_10deg_z_change_mm=delta[3*HZ, :, 2].tolist(),
                       min_hand_height_above_pad_plane_mm=float(run[:, 14].min()),
                       middle_lowest_height_range_mm=[float(run[:,15].min()), float(run[:,15].max())],
                       return_error_mm=distance[-1].tolist())
            stats[name+'_'+CENTRES[idx]] = rec
            pairs.append(run)
            poses.append(matrices)
            print(name, CENTRES[idx], rec, flush=True)
        np.testing.assert_allclose(poses[0], poses[1], rtol=0., atol=1e-7)
        samples.append(pairs)
        attitudes.append(poses)
    out.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(out/'pivots.npz', samples=samples, horizontal=frame, attitudes=attitudes,
                        plane_m=level, frequency=HZ)
    (out/'pivots.json').write_text(json.dumps(stats, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    replay(parser.parse_args().out)
