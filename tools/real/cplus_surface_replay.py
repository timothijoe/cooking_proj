"""Offline prescribed-motion replay of one recorded exchange over the historical flex."""
import argparse
import json
from xml.etree import ElementTree
import mujoco as mj
import numpy as np
from .cplus_height_preview import ROOT, SCENE, HOME, pose


def simulate(depth, centered):
    if mj.__version__ != '3.15.0':
        raise RuntimeError('Use local/runtime/sponge_v1/bin/python')
    source = ROOT.parent/'recordings/omi_right'
    height = json.loads((source/'control_manual70_1798697201678814299.json').read_text())[-1]
    walk = json.loads((source/'control_walk_1798695502673900194.json').read_text())
    rows = [r for r in walk if r['cycle']==1]
    xml = ElementTree.parse(SCENE)
    for node in xml.findall('.//*[@file]'):
        node.set('file',str((SCENE.parent/node.get('file')).resolve()))
    if centered:
        grid = xml.find(".//flexcomp[@name='sponge']")
        xyz = np.fromstring(grid.get('pos'),sep=' ')+.001*np.array([-1.32943,17.24307,0.])
        grid.set('pos',' '.join(map(str,xyz)))
    m = mj.MjModel.from_xml_string(ElementTree.tostring(xml.getroot(),encoding='unicode'))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0)
    d.qpos[:27] = np.r_[np.radians(height['q_deg']),height['hand_rad']]
    mj.mj_forward(m,d)
    jac = np.empty((6,m.nv))
    rot = d.body('Base_R').xmat.reshape(3,3).copy()
    xyz = pose(d)[:3,3].copy()
    xyz[1] = HOME[1,3]-depth
    wrist = np.array([r['tcp_pose'] for r in rows])[:,:3,3]
    path = xyz + (wrist-wrist[0])
    # Reproduce the measured finger positions and Cartesian motion, not force feedback.
    def move(target):
        mj.mj_jacBody(m,d,jac[:3],jac[3:],m.body('r_mount').id)
        delta = rot@(target-pose(d)[:3,3])*.001
        d.qpos[:7] += np.linalg.lstsq(jac[:,:7],np.r_[delta,0.,0.,0.],rcond=1e-6)[0]
        mj.mj_fwdPosition(m,d)
    for p in np.linspace(pose(d)[:3,3],xyz,160):
        move(p)
    fixed = d.qpos[:54].copy()
    times = np.array([r['host_ns']-rows[0]['host_ns'] for r in rows])*1e-9
    fingers = np.array([r['hand_rad'] for r in rows])
    hit = {}
    peak = 0.
    for tick in range(int((times[-1]+.30)/m.opt.timestep)):
        t = max(0.,min(times[-1],tick*m.opt.timestep-.15))
        k = np.clip(np.searchsorted(times,t)-1,0,len(times)-2)
        u = (t-times[k])/(times[k+1]-times[k])
        d.qpos[:54] = fixed
        d.qvel[:54] = 0.
        d.qpos[7:27] = (1-u)*fingers[k]+u*fingers[k+1]
        mj.mj_fwdPosition(m,d)
        move((1-u)*path[k]+u*path[k+1])
        fixed = d.qpos[:54].copy()
        d.ctrl[:] = fixed
        d.qfrc_applied[:54] = d.qfrc_bias[:54]
        mj.mj_step(m,d)
        if np.any(d.warning.number) or not 90. < d.flexvert_xpos[:,2].max()*1000 < 95.:
            raise RuntimeError('unstable flex')
        for c in d.contact:
            for g in c.geom:
                if g < 0:
                    continue
                name = m.body(m.geom_bodyid[g]).name
                if name.startswith('r_'):
                    hit.setdefault(name,round(t,4))
                    peak = max(peak,-1000*c.dist)
    return dict(depth_mm=depth,centered=centered,seconds=times[-1],retreat_mm=rows[-1]['wrist_mm'],
                first_contact_s=hit, max_contact_overlap_mm=peak)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--depth',type=float,default=61.4)
    parser.add_argument('--centered',action='store_true')
    a = parser.parse_args()
    result = simulate(a.depth,a.centered)
    out = ROOT/'cplus_height_01'/f'surface_replay_{a.depth}_{int(a.centered)}.json'
    out.parent.mkdir(exist_ok=True,parents=True)
    out.write_text(json.dumps(result,indent=2))
    print(result)
