"""Offline right-hand translation controls and MuJoCo comparison. No hardware I/O."""
from pathlib import Path
import argparse
import json
import numpy as np
import mujoco as mj

from cooking.real.gamepad_control import Mapping, ABS_RX, ABS_RY, ABS_HAT0Y
from cooking.real.poses import right_standard
from cooking.real.wuji_mount import FLANGE_FROM_HAND

MODES = ('body', 'wrist', 'horizontal')
MOVES = (('forward', ABS_RY, -1), ('back', ABS_RY, 1), ('left', ABS_RX, -1),
         ('right', ABS_RX, 1), ('up', ABS_HAT0Y, -1), ('down', ABS_HAT0Y, 1))
SCENE = Path('local/research/experiments/flat_hover_01/simulation/v6.xml')
UP = np.array([0., 0., 1.])
HZ = 200
TILT = 20.
# Wuji hand coordinates of forward (distal), left, up (dorsal).
HAND_AXES = np.array([[0., 1., 0.], [0., 0., -1.], [-1., 0., 0.]])


def axes_for(mode, base, palm):
    """Columns are forward, left, up in the simulator world."""
    if mode == 'body':
        # B arm base +X forward, -Z left, +Y up.
        return base[:, [0, 2, 1]] * [1., -1., 1.]
    wrist = palm @ HAND_AXES
    if mode == 'wrist':
        return wrist
    if mode != 'horizontal':
        raise ValueError(mode)
    forward = wrist[:, 0].copy()
    forward[2] = 0.
    norm = np.linalg.norm(forward)
    if norm < .10:
        raise ValueError('Wrist heading too close to vertical')
    forward /= norm
    return np.column_stack([forward, np.cross(UP, forward), UP])


class SimPad:
    """Use the Xbox translation mapping with synthetic axes. Lock heading on RB."""
    def __init__(self):
        self.mapping = Mapping(hz=10.)
        self.locked = None

    def tick(self, mode, rb, axes, base, palm):
        if not rb:
            self.locked = None
            return np.zeros(3)
        if self.locked is None:
            self.locked = (mode, axes_for(mode, base, palm))
        if self.locked[0] != mode:
            raise ValueError('Release RB before changing frame')
        return self.locked[1] @ self.mapping.action(axes)[:3]


def scene(path=SCENE):
    m = mj.MjModel.from_xml_path(str(path))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key('flat_hover_01').id)
    mj.mj_forward(m, d)
    ref = right_standard()
    np.testing.assert_allclose(d.qpos[:27], np.r_[np.radians(ref['q_deg']),
                               ref['right_hand']['q_rad']], atol=1e-9)
    base = d.body('Base_R').xmat.reshape(3, 3)
    np.testing.assert_allclose(base[:, 1], UP, atol=1e-7)
    np.testing.assert_allclose(d.body('r_mount').xmat.reshape(3, 3),
                               base @ np.array(ref['tcp_pose'])[:3, :3] @ FLANGE_FROM_HAND,
                               atol=1e-5)
    return m, d


def solve(m, d, pos, rot):
    mount = d.body('r_mount')
    jac = np.empty((6, m.nv))
    for _ in range(60):
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        current = mount.xmat.reshape(3, 3)
        error = np.r_[pos - mount.xpos, .5 * np.cross(current.T, rot.T).sum(axis=0)]
        if np.linalg.norm(error) < 1e-9:
            if np.max(np.abs(current - rot)) > 1e-7:
                raise RuntimeError('IK orientation mismatch')
            return
        mj.mj_jacBody(m, d, jac[:3], jac[3:], mount.id)
        delta = np.linalg.lstsq(jac[:, :7], error, rcond=1e-6)[0]
        d.qpos[:7] += delta / max(1., np.linalg.norm(delta) / .04)
        if np.any((d.qpos[:7] < m.jnt_range[:7, 0]) | (d.qpos[:7] > m.jnt_range[:7, 1])):
            raise ValueError('Right arm joint limit')
    raise RuntimeError('IK did not converge')


def pitch(left, angle):
    x, y, z = left
    k = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    t = np.radians(angle)
    return np.eye(3) + np.sin(t)*k + (1-np.cos(t))*(k@k)


def replay(out, path=SCENE):
    m, d = scene(path)
    mount = d.body('r_mount')
    start, palm = mount.xpos.copy(), mount.xmat.reshape(3, 3).copy()
    base = d.body('Base_R').xmat.reshape(3, 3).copy()
    q0 = d.qpos.copy()
    # Pitch around a point 100 mm towards the fingers to keep the hand above the pad.
    pivot = start + .100 * (palm @ HAND_AXES[:, 0])
    left = axes_for('horizontal', base, palm)[:, 1]
    tip = d.body('r_middle_finger_tip_sensor_frame')
    # Include welded-base links by ancestry, independently of MuJoCo root IDs.
    right = {m.body('Base_R').id}
    for bid in range(1, m.nbody):
        if m.body_parentid[bid] in right:
            right.add(bid)
    geoms = {i for i, b in enumerate(m.geom_bodyid) if b in right}
    ids = [i for i in geoms if m.geom_contype[i] and
           m.body(m.geom_bodyid[i]).name.startswith('r_') and m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH]
    assert ids
    samples = []
    def observe(pos, rot):
        solve(m, d, pos, rot)
        mj.mj_forward(m, d)
        if any(int(g) in geoms for c in d.contact for g in c.geom):
            raise RuntimeError('Active right-arm or hand contact')
        samples.append(np.r_[d.qpos[:7], tip.xpos*1000, mount.xpos*1000])
    for t in np.linspace(0., 1., HZ+1):
        turn = pitch(left, TILT*t*t*(3.-2.*t))
        observe(pivot + turn @ (start - pivot), turn @ palm)
    intro = np.array(samples)
    origin, rot = mount.xpos.copy(), mount.xmat.reshape(3, 3).copy()
    # With fixed hand orientation, all mesh vertices translate by the same vector.
    low = []
    for i in ids:
        j = m.geom_dataid[i]
        a = m.mesh_vertadr[j]
        verts = m.mesh_vert[a:a+m.mesh_vertnum[j]]
        low.append(np.min(verts @ d.geom(i).xmat.reshape(3,3)[2] + d.geom(i).xpos[2]))
    plane = np.max(d.flexvert_xpos[:, 2]) + m.flex_radius[0]
    traces, report = [], {}
    for mode in MODES:
        runs = []
        report[mode] = {}
        for name, key, sign in MOVES:
            samples = []
            d.qpos[:7] = intro[-1, :7]
            pos = origin.copy()
            observe(pos, rot)
            pad = SimPad()
            for direction in [sign, -sign]:
                for _ in range(20):
                    step = pad.tick(mode, True, {key: direction}, base, rot)
                    for _ in range(HZ//10):
                        pos = pos + step * (10./HZ)
                        observe(pos, rot)
                pad.tick(mode, False, {}, base, rot)
            run = np.array(samples)
            delta = run[:, 7:10] - run[0, 7:10]
            np.testing.assert_allclose(delta, run[:, 10:] - run[0, 10:], atol=1e-5)
            np.testing.assert_allclose(delta[-1], 0., atol=1e-5)
            np.testing.assert_allclose(np.linalg.norm(delta[2*HZ]), 20., atol=1e-5)
            report[mode][name] = dict(body_mm=(delta[2*HZ] @ axes_for('body', base, rot)).round(5).tolist(),
                min_height_above_plane_mm=float((min(low)-plane)*1000 + np.min(delta[:, 2])))
            runs.append(run)
        traces.append(runs)
        print(mode, report[mode], flush=True)
    np.testing.assert_array_equal(d.qpos[7:], q0[7:])
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out/'replay.npz', intro=intro, motion=traces, base=base, palm=rot)
    (out/'result.json').write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    replay(parser.parse_args().out)
