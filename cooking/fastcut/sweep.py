"""Add a short outward knife stroke during lift. No slice poses are prescribed."""
import argparse
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.fastcut.retarget import BASE, ORIGIN, TORSO


def smooth(x):
    t = np.clip(x, 0., 1.)
    return t*t*(3-2*t)


def plan(m, travel_mm, height_mm):
    """Pause the feed hand for the sweep. Resume the recorded motion above the food."""
    fps = int(m['fps'])
    edge = m['edge']
    src, offsets, swept = [], [], []
    start = 0
    for j, split in enumerate(np.flatnonzero(m['phase']=='SPLIT')):
        a = split + np.flatnonzero(edge[split:,2] >= .014)[0] - 1
        b = split + np.flatnonzero(edge[split:,2] >= .055)[0]
        src.extend(range(start, a+1))
        offsets.extend([np.zeros(3)]*(a+1-start))
        # Contact higher on the thicker first end piece, then clear the fallen stack.
        h = (height_mm + (7 if j==0 else 0))*.001
        for k in range(1,17):
            y = travel_mm*.001*smooth((k-2)/7)*(1-smooth((k-10)/7))
            z = (edge[a,2] + (h-edge[a,2])*smooth(k/3)
                 + (edge[b,2]-h)*smooth((k-8)/5))
            idx = round(a+(b-a)*smooth(k/15))
            dst = np.array([edge[idx,0],edge[split,1]+y,z])
            src.append(idx)
            offsets.append(dst-edge[idx])
            swept.append(len(src)-1)
        start = b
    src.extend(range(start,len(edge)))
    offsets.extend([np.zeros(3)]*(len(edge)-start))
    src = np.asarray(src)
    # Keep the slow-motion inset after the knife clears the third slice.
    third = np.flatnonzero(m['phase']=='SPLIT')[2]
    clear = third + np.flatnonzero(m['phase'][third:]=='LIFT_CLEAR')[0]
    keep = m['detail_time'] >= m['time'][clear]-1e-6
    dt = np.flatnonzero(src==clear)[-1]/fps - m['time'][clear]
    for key in list(m):
        if key.startswith('detail_'):
            m[key] = m[key][keep]
    m['detail_time'] += dt
    for key in ('poses','tips','errors','edge','joints','guard','Wuji1_Left_poses','Wuji22_Right_poses'):
        m[key] = m[key][src]
    m['phase'] = m['phase'][src].astype('U24')
    m['phase'][swept] = 'SWEEP'
    m['time'] = np.arange(len(src))/fps
    m['sweep_offset'] = np.asarray(offsets)
    m['sweep_mm'] = travel_mm
    m['sweep_height_mm'] = height_mm
    m['edge'] += m['sweep_offset']
    return swept


def solve(m, source, swept):
    """Translate the left wrist at fixed orientation with seven-joint differential IK."""
    model = mj.MjModel.from_xml_path(str((source/'initial_scene.xml').resolve()))
    data = mj.MjData(model)
    yaw = TORSO.T @ TORSO.T
    wrist = model.body('left_link7').id
    arm = [(i,int(name.split('/g')[1])) for i,name in enumerate(m['names'])
           if name.startswith('Arms/') and model.body(model.geom_bodyid[int(name.split('/g')[1])]).name.endswith('_L')]
    assert len(arm)==8
    knife = np.char.startswith(m['names'],'Cleaver/')
    jac = np.zeros((6,model.nv))
    for i in swept:
        delta = m['sweep_offset'][i]
        data.qpos[:7] = m['joints'][i,:7]
        mj.mj_forward(model,data)
        position = data.xpos[wrist] + yaw.T @ delta
        rotation = data.xmat[wrist].copy().reshape(3,3)
        for _ in range(20):
            current = data.xmat[wrist].reshape(3,3)
            err = np.r_[position-data.xpos[wrist], .5*np.cross(current.T,rotation.T).sum(axis=0)]
            if np.linalg.norm(err)<1e-8:
                break
            mj.mj_jacBody(model,data,jac[:3],jac[3:],wrist)
            step = np.linalg.lstsq(jac[:,:7],err,rcond=1e-7)[0]
            data.qpos[:7] += step
            mj.mj_forward(model,data)
        assert np.linalg.norm(err)<1e-7
        lo,hi = model.jnt_range[:7].T
        assert np.all((data.qpos[:7]>=lo)&(data.qpos[:7]<=hi))
        m['joints'][i,:7] = data.qpos[:7]
        for n,g in arm:
            m['poses'][i,n,:,:3] = yaw @ data.geom_xmat[g].reshape(3,3)
            m['poses'][i,n,:,3] = yaw @ (data.geom_xpos[g]-BASE)+BASE*[1,-1,1]-ORIGIN
        m['poses'][i,knife,:,3] += delta
        m['Wuji1_Left_poses'][i,:,:,3] += delta
        m['tips'][i,0] += delta


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('input',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--travel',type=float,default=44.)
    parser.add_argument('--height',type=float,default=18.)
    args = parser.parse_args()
    m = dict(np.load(args.input))
    swept = plan(m,args.travel,args.height)
    solve(m,args.source,swept)
    np.savez_compressed(args.output,**m)
