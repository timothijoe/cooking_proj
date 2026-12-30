"""Fixed middle fingertip, matched gamepad rotations. Offline MuJoCo kinematics only."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.sim2real.wrist_frames import HZ, MODES, UP, axes_for, pitch, scene, solve
from cooking.sim2real.wrist_pivots import ACTIONS, geometry, initial, rotations, target


def distal_direction(d):
    # Longitudinal axis of the distal phalanx oriented proximally. Translate
    # this direction to the material pivot, which is offset from the centreline.
    vector = d.joint('r_middle_finger_dip').xanchor - d.body('r_middle_finger_tip').xpos
    return vector / np.linalg.norm(vector)


def tilt_deg(axis):
    return np.degrees(np.arccos(np.clip(np.dot(axis, UP), -1., 1.)))


def replay(out):
    m, d = scene()
    initial(m, d)
    q0 = d.qpos.copy()
    mount = d.body('r_mount')
    origin, palm = mount.xpos.copy(), mount.xmat.reshape(3, 3).copy()
    base = d.body('Base_R').xmat.reshape(3, 3)
    frames = {mode: axes_for(mode, base, palm) for mode in MODES}
    geoms, local, middle, tip = geometry(m, d)
    distal = d.body('r_middle_finger_distal')
    attached = distal.xmat.reshape(3, 3).T @ (tip-distal.xpos)
    long_axis = distal_direction(d)
    np.testing.assert_allclose(long_axis, distal.xmat.reshape(3, 3)[:, 2], atol=1e-9)
    plane = np.max(d.flexvert_xpos[:, 2]) + m.flex_radius[0]
    report = dict(start_distal_tilt_deg=tilt_deg(long_axis), pivot_mm=(1000*tip).tolist())
    traces = dict(frame_matrices=np.stack(list(frames.values())), tip=tip, hz=HZ)
    for name, key, sign in ACTIONS:
        unit, angles = rotations(key, sign)
        axes = {k: f @ unit for k, f in frames.items()}
        if name == 'yaw':
            axes['distal'] = long_axis
        for mode, axis in axes.items():
            d.qpos[:] = q0
            tag = name+'_'+mode
            rows = []
            for angle in angles:
                rotation = pitch(axis, angle)
                pos, rot = target(origin, palm, tip, rotation)
                solve(m, d, pos, rot)
                mj.mj_forward(m, d)
                if any(int(g) in geoms for c in d.contact for g in c.geom):
                    raise RuntimeError(f'Contact {tag} at {angle} deg')
                mat = mount.xmat.reshape(3, 3)
                if np.max(abs(mat-rot)) > 1e-7:
                    raise RuntimeError('Orientation tracking error')
                tracked = distal.xpos + distal.xmat.reshape(3, 3) @ attached
                heights = (local @ mat[2] + mount.xpos[2] - plane)*1000
                finger = distal_direction(d)
                rows.append(np.r_[d.qpos[:7], angle, mount.xpos*1000, tracked*1000,
                                  heights.min(), heights[middle].min(), finger, tilt_deg(finger)])
            run = np.array(rows)
            delta = run[:, 8:11] - origin*1000
            dist = np.linalg.norm(delta, axis=1)
            drift = np.linalg.norm(run[:, 11:14] - tip*1000, axis=1)
            radius = np.linalg.norm(np.cross(tip-origin, axis))*1000
            np.testing.assert_allclose(dist, 2*radius*np.sin(np.radians(abs(angles))/2), atol=1e-5)
            np.testing.assert_allclose(drift, 0, atol=1e-5)
            np.testing.assert_array_equal(d.qpos[7:], q0[7:])
            if abs(axis[2]) > 1-1e-10:
                np.testing.assert_allclose(delta[:, 2], 0, atol=1e-5)
            if mode == 'distal':
                np.testing.assert_allclose(run[:, 16:19]-long_axis, 0, atol=1e-7)
            report[tag] = dict(axis_in_world=axis.tolist(), max_wrist_mm=float(dist.max()),
                               dz_plus10_mm=float(delta[HZ, 2]), dz_minus10_mm=float(delta[3*HZ, 2]),
                               max_tip_error_mm=float(drift.max()),
                               min_hand_height_above_pad_plane_mm=float(run[:, 14].min()),
                               distal_tilt_range_deg=[float(run[:, 19].min()), float(run[:, 19].max())])
            traces[tag] = run
            traces['axis_'+tag] = axis
            print(tag, report[tag], flush=True)
    np.testing.assert_allclose(traces['yaw_body'], traces['yaw_horizontal'], atol=1e-7)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out/'axes.npz', **traces)
    (out/'results.json').write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    replay(parser.parse_args().out)
