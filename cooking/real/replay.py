"""Offline A trials. Prescribed wrist axis and independent finger PD dynamics."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .resources import MODEL, RECORDINGS, RESULTS
from .wuji_right import Model

OUT = RESULTS / 'mujoco_v1'
FINGERS = ('index', 'middle', 'ring')
ACTIVE = slice(4, 16)


def model():
    path = MODEL.with_name('right_with_mount.urdf')
    robot = ET.parse(path).getroot()
    ET.SubElement(ET.SubElement(robot, 'mujoco'), 'compiler', meshdir=str(path.parent),
                  fusestatic='false', discardvisual='false', balanceinertia='true')
    urdf = mj.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'))
    names = [j.get('name') for j in robot.findall("joint[@type='revolute']")]
    assert len(names) == 20 and names == [urdf.joint(i).name for i in range(20)]
    with TemporaryDirectory() as tmp:
        xml = str(Path(tmp)/'hand.xml')
        mj.mj_saveLastXML(xml, urdf)
        root = ET.parse(xml).getroot()
    for body in root.iter('body'):
        for geom in body.findall('geom'):
            if geom.get('group') != '1':
                body.remove(geom)
    ET.SubElement(root, 'option', gravity='0 0 0', timestep='.001', integrator='implicitfast')
    act = ET.SubElement(root, 'actuator')
    for name in names[ACTIVE]:
        ET.SubElement(act, 'position', joint=name, kp='5', kv='0.1')
    visual = ET.SubElement(root,'visual')
    ET.SubElement(visual,'global',offwidth='1000',offheight='850')
    ET.SubElement(visual,'headlight',ambient='.38 .4 .44',diffuse='.52 .52 .52',specular='.23 .23 .23')
    ET.SubElement(visual,'quality',offsamples='4')
    world = root.find('worldbody')
    ET.SubElement(world,'light',pos='0.3 -0.1 0.3',dir='-1 0 -1',diffuse='.46 .48 .5',castshadow='false')
    ET.SubElement(world,'light',pos='-0.2 0.2 -0.2',dir='1 -1 1',diffuse='.46 .5 .54',castshadow='false')
    ET.SubElement(world,'camera',name='cam',pos='-.13 .48 -.043',xyaxes='-0.96 -0.28 0 .03 -.1 1',
                  projection='orthographic',fovy='.237')
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))


def tips(m, q):
    d = mj.MjData(m)
    ids = [m.body(f'r_{name}_finger_tip').id for name in FINGERS]
    xyz = []
    for angles in q:
        d.qpos[:] = angles
        mj.mj_kinematics(m, d)
        xyz.append((d.xpos[ids]-d.body('r_wrist').xpos) @ d.body('r_wrist').xmat.reshape(3,3))
    return np.asarray(xyz)*1000


def run(m, path, dest):
    info = json.loads(path.read_text())
    assert info['mode']=='A' and info['axis']=='-Z'
    samples = info.pop('samples')
    t, stage, actual, ref = np.asarray([s[:4] for s in samples], float).T
    t -= t[0]
    q, target = np.asarray([s[4:6] for s in samples], float).transpose(1,0,2)
    assert np.isfinite([q,target]).all() and np.all(np.diff(t)>0)
    d = mj.MjData(m)
    d.qpos[:] = q[0]
    sim = np.empty_like(q)
    sim[0] = q[0]
    dt = m.opt.timestep
    # The sample is read before sending this row's command. Hold to next sample.
    for i, steps in enumerate(np.diff(np.rint(t/dt).astype(int))):
        d.ctrl[:] = target[i, ACTIVE]
        mj.mj_step(m,d,nstep=int(steps))
        sim[i+1] = d.qpos
    assert np.isfinite(sim).all() and abs(d.time-t[-1]) <= dt
    a,b = tips(m,q), tips(m,sim)
    fk = Model()
    for i in (0, len(t)//2, -1):
        check = [fk.fk(f,q[i,4*f:4*f+4]) for f in (1,2,3)]
        np.testing.assert_allclose(a[i],check,atol=.006,rtol=0)
    diff = np.linalg.norm(a-b,axis=2)
    wrist = actual-ref
    angle = np.degrees(q[:,ACTIVE]-sim[:,ACTIVE])
    np.savez_compressed(dest,t=t,stage=stage,actual=actual,ref=ref,q=q,target=target,sim=sim,
                        real_tips=a,sim_tips=b,diff=diff,angle=angle)
    return dict(file=path.name,count=len(t),seconds=t[-1],stages=int(stage.max()+1),
                wrist_final_mm=actual[-1],ref_final_mm=ref[-1],
                wrist_mae_mm=np.abs(wrist).mean(),wrist_max_mm=np.abs(wrist).max(),
                angle_rmse_deg=np.sqrt(np.mean(angle**2)),angle_max_deg=np.abs(angle).max(),
                tip_mean_mm=diff.mean(),tip_max_mm=diff.max(),tip_p95_mm=np.percentile(diff,95),
                per_tip_mean_mm=diff.mean(0).tolist())


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    m = model()
    rows = []
    for k,p in enumerate(sorted(RECORDINGS.glob('pair-A-*.json')),1):
        rows.append(run(m,p,OUT/f'trial_{k:02d}.npz'))
        print(k, *(round(rows[-1][key],3) for key in
                    ('wrist_mae_mm','wrist_max_mm','angle_rmse_deg','tip_mean_mm','tip_max_mm')),flush=True)
    if not rows:
        raise FileNotFoundError(RECORDINGS)
    (OUT/'metrics.json').write_text(json.dumps(rows,indent=2)+'\n')


if __name__ == '__main__':
    main()
