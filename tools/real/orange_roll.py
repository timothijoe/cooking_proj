"""Offline only. Free mandarin on a plane with the three passive V5-B policies."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from tools.produce import sample, DEFAULT
from . import cplus_orange_b as b

R = np.array([np.cross(b.BACK_HAND,b.UP), b.BACK_HAND, b.UP])
CASES = ('reference','half','soft_middle')
ROUNDS = 5


def vec(a):
    return ' '.join(map(str,np.ravel(a)))


def bench(key, mass, friction, dt, offset):
    fruit = sample(key)
    xml = b.hand_xml()
    world = xml.find('worldbody')
    for body in world.iter('body'):
        body.set('gravcomp','1')
    hand = world.find('body')
    hand.set('quat', vec(Rotation.from_matrix(R).as_quat()[[3,0,1,2]]))
    # Two driven coordinates represent a fixed-orientation high-inertia position stage.
    stage = ET.Element('body',name='stage',gravcomp='1')
    world.remove(hand)
    world.append(stage)
    ET.SubElement(stage,'inertial',mass='100',pos='0 0 0',diaginertia='1 1 1')
    ET.SubElement(stage,'joint',type='slide',axis='0 1 0')
    ET.SubElement(stage,'joint',type='slide',axis='0 0 1')
    stage.append(hand)
    ET.SubElement(world,'geom',name='board',type='plane',size='.5 .5 .01',
                  friction=f'{friction} .001 .0003',priority='2',condim='6',solref='.004 1')
    # One rigid convex collision hull. Keep the GLB's mass centre and inertia.
    ET.SubElement(xml.find('asset'),'mesh',name='hull',vertex=vec(fruit.vertices),
                  face=vec(fruit.faces), maxhullvert='900')
    orange = ET.SubElement(world,'body',name='mandarin',pos='0 0 .0003')
    ET.SubElement(orange,'freejoint')
    inertia = fruit.moment_inertia*mass/fruit.mass
    ET.SubElement(orange,'inertial',mass=str(mass),pos=vec(fruit.center_mass),
                  fullinertia=vec(inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    ET.SubElement(orange,'geom',name='fruit',type='mesh',mesh='hull',
                  friction='.65 .001 .0001',priority='1',condim='4',solref='.005 1')
    m = mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
    m.opt.timestep=dt
    m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST
    m.opt.cone=mj.mjtCone.mjCONE_ELLIPTIC
    m.opt.impratio=5
    if not np.array_equal(m.actuator_trnid[:,0],np.arange(2,22)):
        raise ValueError('joint order')
    d=mj.MjData(m)
    d.qpos[2:22]=b.Q
    mj.mj_forward(m,d)
    # Same C+ reference for all three hands, not the individual first touch.
    tips=[]
    for i in range(26):
        if m.body(m.geom_bodyid[i]).name.startswith('r_middle_finger_'):
            mesh=m.geom_dataid[i]
            k=m.mesh_vertadr[mesh]
            tips.extend(m.mesh_vert[k:k+m.mesh_vertnum[mesh]]@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i])
    low=np.array(tips)[np.argmin(np.array(tips)[:,2])]
    m.body('stage').pos[:]=[0,offset*.001,fruit.extents[2]]-low
    return m


def simulate(args):
    opt,case=args
    m=bench(opt.sample,opt.mass,opt.friction,opt.dt,opt.offset)
    d=mj.MjData(m)
    g=np.repeat([1.,*b.PROFILES[case],1.],4)
    m.actuator_gainprm[:,0]=g
    m.actuator_biasprm[:,1]=-g
    dq=b.preset_delta() if case=='soft_middle' else np.zeros(20)
    d.qpos[2:22]=b.Q+dq
    d.qpos[1]=.003
    fruit=m.geom('fruit').id
    plane=m.geom('board').id
    digits=[next((j for j,name in enumerate(b.DIGITS) if name+'_finger' in m.body(k).name),3) for k in m.geom_bodyid]
    plan=b.trajectory()
    n=round(b.DT/opt.dt)
    if not np.isclose(n*opt.dt,b.DT):
        raise ValueError('dt must divide 5 ms')
    # Settle, approach, hold, then five successive rounds. No feedback or reset.
    approach=np.linspace(3.,-opt.depth,round((opt.depth+3)/(.005*2))+1)
    targets=[(0,0,0.,0.,b.Q,h) for h in [*([3.]*400),*approach,*([-opt.depth]*100)]]
    for j in range(ROUNDS):
        targets.extend((j+1,s,p,x+5*j,q,-opt.depth) for s,p,x,q in plan)
    targets.extend([(ROUNDS,0,100.,5*ROUNDS,b.Q,-opt.depth)]*200)
    last=d.qpos[:2].copy()
    history=[]
    f=np.zeros(6)
    for j,s,phase,x,q,z in targets:
        goal=np.array([x,z])*.001
        dx=(goal-last)/n
        d.ctrl[:]=q+dq
        force=np.zeros(4)
        for k in range(n):
            d.qpos[:2]=last+k*dx
            d.qvel[:2]=dx/opt.dt
            mj.mj_step(m,d)
            for i,c in enumerate(d.contact):
                a,bid=map(int,c.geom)
                if plane in (a,bid):
                    if fruit not in (a,bid):
                        raise ValueError('hand touched table')
                elif fruit in (a,bid):
                    mj.mj_contactForce(m,d,i,f)
                    force[digits[a+bid-fruit]]+=max(0.,f[0])/n
                else:
                    raise ValueError('self contact')
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise ValueError('unstable')
        last=goal
        d.qpos[:2]=goal
        mj.mj_fwdPosition(m,d)
        history.append((d.time,j,s,phase,x,z,force,d.geom_xpos[1:27].copy(),
                        d.geom_xmat[1:27].copy(),d.body('mandarin').xipos.copy(),
                        d.body('mandarin').xpos.copy(),d.body('mandarin').xmat.copy(),d.qpos[2:22].copy()))
    keys='t cycle half phase retreat height force pos mat com origin rot hand'.split()
    a={k:np.array(v) for k,v in zip(keys,zip(*history))}
    rot=a['rot'].reshape(-1,3,3)
    # Horizontal change of the centre, tilt of the original vertical, full orientation.
    def measures(at):
        rel=rot@rot[at].T
        return (1000*np.linalg.norm(a['com'][:,:2]-a['com'][at,:2],axis=1),
                np.degrees(np.arccos(np.clip(rel[:,2,2],-1.,1.))),
                np.degrees(Rotation.from_matrix(rel).magnitude()))
    start=np.flatnonzero(a['cycle'])[0]-1
    a['shift'],a['tilt'],a['angle']=measures(399)
    shift,tilt,angle=measures(start)
    a['stage_origin']=m.body('stage').pos.copy()
    np.savez_compressed(opt.out/(case+'.npz'),**a)
    parts=[]
    for i in range(1,ROUNDS+1):
        moving=(a['cycle']==i)&(a['phase']>20)&(a['phase']<80)
        f1=a['force'][moving&(a['half']==1)]
        f2=a['force'][moving&(a['half']==2)]
        parts.append(dict(cycle=i,support_min_n=float(min(f1[:,1:3].min(),f2[:,0].min())),
                          swing_peak_n=float(max(f1[:,0].max(),f2[:,1:3].max())),
                          no_contact_pct=float(100*np.mean(a['force'][moving].sum(axis=1)<.001))))
    return dict(case=case, peak_shift_mm=float(a['shift'][399:].max()),peak_tilt_deg=float(a['tilt'][399:].max()),
                end_shift_mm=float(a['shift'][-1]),end_tilt_deg=float(a['tilt'][-1]),
                peak_orientation_deg=float(a['angle'][399:].max()),peak_finger_n=float(a['force'].max()),
                other_peak_n=float(a['force'][:,3].max()),walk_peak_mm=float(shift[start:].max()),
                walk_peak_tilt_deg=float(tilt[start:].max()),rounds=parts)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    parser.add_argument('--sample',default=DEFAULT)
    parser.add_argument('--mass',type=float,default=.19)
    parser.add_argument('--friction',type=float,default=.5)
    parser.add_argument('--depth',type=float,default=9.)
    parser.add_argument('--offset',type=float,default=-10.)
    parser.add_argument('--dt',type=float,default=.0005)
    opt=parser.parse_args()
    opt.out.mkdir(parents=True,exist_ok=False)
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows=list(pool.map(simulate,[(opt,c) for c in CASES]))
    (opt.out/'summary.json').write_text(json.dumps(dict(settings=vars(opt),results=rows),indent=2,default=str))
    for row in rows:
        print(row['case'],row['peak_shift_mm'],row['peak_tilt_deg'],row['walk_peak_mm'],row['other_peak_n'])
