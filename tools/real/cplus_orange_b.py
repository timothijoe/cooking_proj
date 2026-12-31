"""V5-B passive impedance bench. Prescribed sphere motion, no hardware I/O."""
import argparse
import csv
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from cooking.real.cplus_gait import paths
from cooking.real.hand_clearance import _vertical
from cooking.real.poses import right_standard
from cooking.real.poses.cplus import CPLUS_RAD
from cooking.real.resources import MODEL
from cooking.real.wuji_mount import palm_rotation
from cooking.real.orange_profile import preset_delta, SCALES
from cooking.real.wuji_right import Model as Model  # public kinematics helper for the bench
from cooking.sim2real.cplus_position import DT, fast_strokes

Q = np.array(CPLUS_RAD)
TCP = np.array(right_standard()['tcp_pose'])
UP, _ = _vertical(TCP[:3, :3], TCP[1, 3])
BACK = -TCP[:3, 2].copy()
BACK[1] = 0.
BACK /= np.linalg.norm(BACK)
# Same mount correction as the vertical transform.
ANGLE = 2*np.arctan(8.1995e-6)
BACK_HAND = (BACK @ palm_rotation(TCP[:3, :3])) @ np.array([
    [np.cos(ANGLE), -np.sin(ANGLE), 0.], [np.sin(ANGLE), np.cos(ANGLE), 0.], [0., 0., 1.]])
DIGITS = ('index', 'middle', 'ring')
# Relative simulation gains only. No mapping to the legacy firmware's MIT units.
PROFILES = {'reference': (1., 1., 1.), 'half': (.5, .5, .5),
            'quarter': (.25, .25, .25), 'soft_middle': SCALES}


def hand_xml():
    """One copy of the right hand, with simulated joint impedance."""
    root = ET.parse(MODEL).getroot()
    for mesh in root.iter('mesh'):
        mesh.set('filename', str((MODEL.parent/mesh.get('filename')).resolve(strict=True)))
    ET.SubElement(ET.SubElement(root, 'mujoco'), 'compiler', strippath='false', fusestatic='false')
    spec = mj.MjSpec.from_string(ET.tostring(root, encoding='unicode'))
    xml = ET.fromstring(spec.to_xml())
    act = ET.SubElement(xml, 'actuator')
    for joint in xml.iter('joint'):
        ET.SubElement(act, 'position', joint=joint.get('name'), kp='1', kv='.02')
    # Exclude only the same palm/MCP assembly overlaps as hand_clearance.
    contact = ET.SubElement(xml, 'contact')
    for body in xml.iter('body'):
        if body.get('name', '').endswith(('_proximal', '_proximal_abd')):
            ET.SubElement(contact, 'exclude', body1='r_wrist', body2=body.get('name'))
    return xml


def model(diameter, dt=.0005):
    """Prescribe the fruit position in the hand frame via two slide joints."""
    xml = hand_xml()
    fruit = ET.SubElement(xml.find('worldbody'), 'body', name='fixture')
    for direction in (UP, -BACK_HAND):
        ET.SubElement(fruit, 'joint', type='slide', axis=' '.join(map(str, direction)))
    ET.SubElement(fruit, 'geom', name='orange', type='sphere', size=str(diameter/2000),
                  mass='100', friction='.65 .005 .0001', solref='.005 1', priority='1')
    m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
    m.opt.gravity[:] = 0.
    m.opt.timestep = dt
    m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    if ([m.joint(i).name for i in range(20)] != right_standard()['right_hand']['joint_names']
            or not np.array_equal(m.actuator_trnid[:, 0], np.arange(20))):
        raise ValueError('Hand model or actuator order mismatch')
    d = mj.MjData(m)
    d.qpos[:20] = Q
    mj.mj_forward(m, d)
    # The sphere apex is tangent to the nominal lowest middle-finger vertex.
    middle = []
    groups = {}
    for i in range(m.ngeom):
        name = m.body(m.geom_bodyid[i]).name
        for j, finger in enumerate(DIGITS):
            if name in (f'r_{finger}_finger_distal', f'r_{finger}_finger_tip_sensor_frame'):
                groups[i] = j
                if j == 1:
                    mesh = m.geom_dataid[i]
                    k = m.mesh_vertadr[mesh]
                    v = m.mesh_vert[k:k+m.mesh_vertnum[mesh]]
                    middle.extend(v @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i])
    if len(groups) != 6:
        raise ValueError('Unexpected finger collision meshes')
    apex = middle[np.argmin(np.array(middle) @ UP)]
    m.body('fixture').pos[:] = apex - UP*diameter/2000
    return m, groups


def trajectory():
    """Replay V4's two 4 mm strokes with prescribed 0.5 s wrist traverses."""
    table, _ = paths(5., rotation=TCP[:3, :3], back=BACK, lift_mm=4)
    # Normalized distance during a 500 ms traverse with 150 ms ramps.
    t = np.arange(1, 101)*DT
    u = np.minimum(t, .5-t)
    distance = np.where(u<.15, u**2/.30, u-.075)/.35
    traverse = 20 + 60*np.where(t<=.25, distance, 1-distance)
    targets = []
    for stage, (rise, fall) in enumerate(fast_strokes(table)):
        for phase in [*rise[1:], *traverse, *([80.]*10),
                      *fall[1:], *([100.]*10)]:
            k = min(99, int(phase))
            q = table[stage, k] + (phase-k)*(table[stage, k+1]-table[stage, k])
            x = 2.5*(stage+np.clip((phase-20.)/60., 0., 1.))
            targets.append((stage+1, phase, x, q))
    return targets


def run(bench, plan, profile, depth, *, curved=False):
    m, groups = bench
    gains = np.repeat([1., *PROFILES[profile], 1.], 4)
    m.actuator_gainprm[:, 0] = gains
    m.actuator_biasprm[:, 1] = -gains
    d = mj.MjData(m)
    delta = preset_delta() if curved else np.zeros_like(Q)
    d.qpos[:20] = Q + delta
    d.qpos[20] = -.001
    sphere = m.geom('orange').id
    wrench = np.zeros(6)
    data = []
    n = round(DT/m.opt.timestep)
    # Probe depths measured from nominal middle-finger tangency, not HOME.
    descent = np.linspace(-1., depth, round((depth+1.)/(2.*DT))+1)
    route = [(0, 0., 0., Q, z) for z in descent]
    route.extend([(0, 0., 0., Q, depth)]*100)
    route.extend((s, p, x, q, depth) for s, p, x, q in plan)
    last = np.array([-.001, 0.])
    peak = np.zeros(3)
    max_error = 0.
    for stage, phase, x, q, z in route:
        target = np.array([z, x])*.001
        step = (target-last)/n
        d.ctrl[:] = q + delta
        forces = np.zeros((n, 3))
        for sub in range(n):
            d.qpos[20:] = last+sub*step
            d.qvel[20:] = step/m.opt.timestep
            mj.mj_step(m, d)
            if np.any(d.qpos[:20] <= m.jnt_range[:20, 0]) or np.any(d.qpos[:20] >= m.jnt_range[:20, 1]):
                raise RuntimeError('Joint outside model limits')
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise RuntimeError('Invalid dynamics')
            for i, c in enumerate(d.contact):
                if sphere not in c.geom:
                    raise RuntimeError('Unexpected hand self-contact')
                finger = groups.get(sum(map(int, c.geom))-sphere)
                if finger is None:
                    raise RuntimeError('Contact outside the three distal fingers')
                mj.mj_contactForce(m, d, i, wrench)
                forces[sub, finger] += max(0., wrench[0])
        peak = np.maximum(peak, forces.max(axis=0))
        max_error = max(max_error, float(np.degrees(abs(d.ctrl-d.qpos[:20])).max()))
        data.append([d.time, stage, phase, z, x, *forces.mean(axis=0)])
        last = target
    data = np.array(data)
    hold = data[data[:, 1] == 0][-40:, 5:].mean(axis=0)
    row = dict(shape="curve" if curved else "flat", profile=profile, depth_mm=depth, peak_any_n=peak.max(), max_error_deg=max_error)
    row.update({name+'_hold_n': value for name, value in zip(DIGITS, hold, strict=True)})
    for s, active, support in ((1, [0], [1, 2]), (2, [1, 2], [0])):
        # Same comparison window in every case, no force input to the trajectory.
        f = data[(data[:, 1] == s) & (data[:, 2] > 20) & (data[:, 2] < 80), 5:]
        row[f'half{s}_support_min_n'] = f[:, support].min()
        row[f'half{s}_moving_max_n'] = f[:, active].max()
    return row, data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='new directory for CSV and traces')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    plan = trajectory()
    rows = []
    for diameter in (70, 80, 90):
        bench = model(diameter)
        for depth in (2., 9.):
            cases = [(key, False) for key in PROFILES]
            if depth == 9.:
                cases.extend([('reference', True), ('soft_middle', True)])
            for profile, curved in cases:
                row, data = run(bench, plan, profile, depth, curved=curved)
                rows.append(dict(diameter_mm=diameter, **row))
                np.savetxt(args.output/f"d{diameter}_z{depth:g}_{row['shape']}_{profile}.csv", data,
                           delimiter=',', comments='', fmt='%.7f',
                           header='time_s,half,phase,depth_mm,retreat_mm,index_n,middle_n,ring_n')
    sensitivity = []
    for dt in (.0005, .00025):
        bench = model(80, dt)
        for depth in (8., 9., 10.):
            row, _ = run(bench, plan, 'soft_middle', depth, curved=True)
            sensitivity.append(dict(diameter_mm=80, timestep_s=dt, **row))
    for filename, results in (('summary.csv', rows), ('sensitivity.csv', sensitivity)):
        with (args.output/filename).open('x') as stream:
            writer = csv.DictWriter(stream, fieldnames=results[0])
            writer.writeheader()
            writer.writerows(results)
    print(mj.__version__, len(rows), len(sensitivity), args.output)


if __name__ == '__main__':
    main()
