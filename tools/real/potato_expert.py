"""Offline MIT_V2-form expert on the revised potato, with isolated force audit."""
import argparse
import copy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import trimesh
from cooking.sim2real.potato_expert import Expert,HandKinematics,Settings,DT,PHASES
from tools.real import orange_roll as old

MESH=Path('local/research/experiments/potato_mesh_165235_v2/potato_geometry.glb')
Q0=old.b.Q+old.b.preset_delta()


def build(dt=.0005,friction=.5,mass=.19,joint_friction=0.,empty=False):
    m=old.bench('potato-feishu_20261231-001',mass,friction,dt,-10)
    with tempfile.TemporaryDirectory() as t:
        path=Path(t)/'scene.xml'
        mj.mj_saveLastXML(str(path),m)
        root=ET.parse(path).getroot()
    stage=root.find(".//body[@name='stage']")
    stage.set('pos',old.vec(m.body('stage').pos-[.0025,.020,0]))
    joints=stage.findall('joint')
    joints[0].set('name','wrist_retreat');joints[1].set('name','wrist_height')
    for axis,name in [('1 0 0','wrist_pitch'),('0 1 0','wrist_roll')]:
        stage.insert(3,ET.Element('joint',type='hinge',axis=axis,name=name,limited='false'))
    # Keep explicit order y,z,pitch,roll.
    for j in stage.findall('joint'):stage.remove(j)
    for k,(name,axis,kind) in enumerate([('wrist_retreat','0 1 0','slide'),('wrist_height','0 0 1','slide'),('wrist_pitch','1 0 0','hinge'),('wrist_roll','0 1 0','hinge')]):
        stage.insert(k,ET.Element('joint',name=name,axis=axis,type=kind,limited='false'))
    for body in stage.iter('body'):
        body.set('gravcomp','1')
        for j in body.findall('joint'):
            if not j.get('name','').startswith('wrist_'):j.set('frictionloss',str(joint_friction))
    fruit=trimesh.load_mesh(MESH,process=False)
    mesh=root.find(".//mesh[@name='hull']")
    mesh.attrib.clear();mesh.attrib.update(name='hull',vertex=old.vec(fruit.vertices),face=old.vec(fruit.faces),maxhullvert='900')
    body=root.find(".//body[@name='mandarin']")
    body.set('quat',old.vec([np.cos(np.radians(4)),0,0,np.sin(np.radians(4))]))
    I=fruit.moment_inertia*mass/fruit.mass
    inertial=body.find('inertial');inertial.attrib.clear()
    inertial.attrib.update(mass=str(mass),pos=old.vec(fruit.center_mass),fullinertia=old.vec(I[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    if empty:
        for g in body.iter('geom'):g.set('contype','0');g.set('conaffinity','0')
    # Position actuator implements tau=clip(kp*(qref-q)-kd*v,+/-0.08 Nm).
    for a in root.find('actuator'):
        a.set('forcerange','-.08 .08');a.set('forcelimited','true')
    robot=copy.deepcopy(root)
    world=robot.find('worldbody')
    for x in list(world):
        if x.tag=='body' and x.get('name')=='stage':continue
        world.remove(x)
    return root,ET.tostring(robot,encoding='unicode')


def step(m,d,wrist,qcmd,dt,zero_audit=False):
    n=round(DT/dt)
    start=d.qpos[:4].copy()
    speed=(wrist-start)/DT
    d.ctrl[:]=qcmd
    forces=[];bad=set();tau_error=0.;saturated=0
    fruit=m.geom('fruit').id;board=m.geom('board').id
    digits=[next((i for i,name in enumerate(('index','middle','ring')) if name+'_finger' in m.body(b).name),3) for b in m.geom_bodyid]
    f=np.zeros(6)
    for i in range(n):
        d.qpos[:4]=start+speed*i*dt;d.qvel[:4]=speed
        expected=np.clip(qcmd-d.qpos[4:24]-.02*d.qvel[4:24],-.08,.08)
        mj.mj_step(m,d)
        tau_error=max(tau_error,float(np.max(abs(d.actuator_force-expected))))
        saturated+=int(np.any(abs(d.actuator_force)>=.07999))
        force=np.zeros(4)
        for j,c in enumerate(d.contact):
            a,b=map(int,c.geom)
            if fruit in (a,b) and board not in (a,b):
                mj.mj_contactForce(m,d,j,f)
                force[digits[a+b-fruit]]+=max(0.,f[0])
            elif fruit not in (a,b):bad.add((a,b))
        forces.append(force)
    d.qpos[:4]=wrist;d.qvel[:4]=speed
    mj.mj_forward(m,d)
    if d.warning.number.any() or not np.isfinite(d.qpos).all():raise RuntimeError('invalid physics')
    F=np.array(forces)
    if zero_audit:F*=0
    return F,bad,tau_error,saturated


def run(out,dt=.0005,height=0.,friction=.5,joint_friction=0.,mass=.19,mode='expert',zero_audit=False,empty=False,max_time=180):
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    for src in (Path(__file__),Path('cooking/sim2real/potato_expert.py')):
        (out/(src.parent.name+'_'+src.name)).write_bytes(src.read_bytes())
    root,robot_xml=build(dt,friction,mass,joint_friction,empty)
    (out/'scene.xml').write_text(ET.tostring(root,encoding='unicode'))
    (out/'robot.xml').write_text(robot_xml)
    m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    kin=HandKinematics(robot_xml)
    wrist=np.array([0.,.003+height/1000,0.,0.])
    q=Q0.copy()
    # Ring inward preset is robot-space only; no potato geometry query.
    points=kin.points(wrist,q);points[2,0]+=7.
    q,err=kin.solve(wrist,points,q)
    if err>.05:raise ValueError(err)
    d=mj.MjData(m);d.qpos[:4]=wrist;d.qpos[4:24]=q
    mj.mj_forward(m,d)
    # Independent empty calibration on the same robot (no object in this model).
    cm=kin.model;cd=mj.MjData(cm);cd.qpos[:4]=wrist;cd.qpos[4:]=q;cd.ctrl[:]=q
    calib=[]
    for i in range(400):
        for _ in range(round(DT/dt)):
            cd.qpos[:4]=wrist;cd.qvel[:4]=0
            mj.mj_step(cm,cd)
        if i>=300:calib.append(q-cd.qpos[4:])
    offset=np.median(calib,axis=0)
    controller=Expert(kin,q,wrist,offset,adaptive=mode!='fixed_wrist')
    for _ in range(400):step(m,d,wrist,q,dt)
    hist=[];sub=[];unexpected=set();terr=0.;sat=0;terminal_ticks=0
    for k in range(round(max_time/DT)):
        w,cmd,info=controller.update(d.qpos[4:24].copy(),d.qvel[4:24].copy(),d.qpos[:4].copy())
        F,bad,err,s=step(m,d,w,cmd,dt,zero_audit)
        unexpected.update(bad);terr=max(terr,err);sat+=s
        sub.append(F)
        hist.append(dict(**info,t=k*DT,qpos=d.qpos.copy(),qvel=d.qvel.copy(),ctrl=cmd,wrist=w,
                         force=F.mean(0),peak=F.max(0),com=d.body('mandarin').xipos.copy(),rot=d.body('mandarin').xmat.copy()))
        if k%1000==0:print(out.name,round(k*DT,2),controller.round,controller.half,controller.phase,controller.filtered.round(3),w.round(4),flush=True)
        if controller.phase in ('done','fault'):
            terminal_ticks+=1
            if terminal_ticks>=round((1. if controller.phase=='done' else .1)/DT):break
    a={key:np.asarray([r[key] for r in hist]) for key in hist[0]}
    a['sub']=np.array(sub)
    np.savez_compressed(out/'trace.npz',**a)
    report=metrics(a,controller,unexpected,terr,sat)
    report.update(initial_q=q.tolist(),initial_wrist=wrist.tolist(),settings=dict(dt=dt,height=height,friction=friction,joint_friction=joint_friction,mass=mass,mode=mode,empty=empty,zero_audit=zero_audit),controller=asdict(controller.cfg),calibration=offset.tolist(),mesh_sha256=hashlib.sha256(MESH.read_bytes()).hexdigest(),events=controller.events)
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('events','controller','calibration')},indent=2),flush=True)
    return report


def metrics(a,c,bad,terr,sat):
    walk=a['round']>0
    travel=a['phase']==PHASES.index('travel')
    support=~a['moving']
    F=a['force'][:,:3]
    at=np.flatnonzero(walk)[0] if walk.any() else len(F)-1
    shift=np.linalg.norm(a['com'][:,:2]-a['com'][at,:2],axis=1)*1000
    R=a['rot'].reshape(-1,3,3)
    tilt=np.degrees(np.arccos(np.clip((R@R[at].T)[:,2,2],-1,1)))
    duration=lambda x:float(np.count_nonzero(x)*DT)
    ready=a['ready']
    sustained=walk&(a['phase']!=PHASES.index('done'))
    sub=a['sub'][:,:,:3]
    lost_sub=(sub.max(2)<.001)&walk[:,None]
    required=support.copy()
    required[a['phase']==PHASES.index('done')]=True
    missed_sub=(np.any(required[:,None,:]&(sub<.001),axis=2))&walk[:,None]
    min_support=float(np.where(required[walk,None,:],sub[walk],np.inf).min()) if walk.any() else 0.
    final_min=float(F[a['phase']==PHASES.index('done')].min()) if np.any(a['phase']==PHASES.index('done')) else 0.
    false=(ready & (F<.005))
    return dict(completed_rounds=8 if c.phase=='done' else max(0,c.round-1),terminal=c.phase,reason=c.reason,duration_s=len(F)*DT,
                walk_duration_s=float((len(F)-at)*DT) if walk.any() else 0.,all_lost_s=duration(walk&(F.max(1)<.001)),
                support_missing_s=duration(travel&np.any(support&(F<.001),axis=1)),
                support_weak_s=duration(travel&np.any(support&(F<.08),axis=1)),
                sustained_support_missing_s=duration(sustained&np.any(support&(F<.001),axis=1)),
                substep_all_lost_s=float(lost_sub.sum()*DT/sub.shape[1]),
                substep_support_missing_s=float(missed_sub.sum()*DT/sub.shape[1]),
                min_required_support_N=min_support,final_hold_min_N=final_min,
                drag_s=duration(travel&np.any(a['moving']&(F>.001),axis=1)),
                peak_N=float(a['peak'][:,:3].max()),peak_other_N=float(a['peak'][:,3].max()),
                shift_mm=float(shift[walk].max()) if walk.any() else 0.,tilt_deg=float(tilt[walk].max()) if walk.any() else 0.,
                false_ready_samples=int(false.sum()),ready_samples=int(ready.sum()),
                wrist_height_range_mm=(1000*a['wrist'][:,1][[0,-1]]).tolist(),
                tilt_range_deg=np.degrees(np.max(abs(a['wrist'][:,2:]),axis=0)).tolist(),
                torque_formula_max_error=terr,saturated_substeps=sat,unexpected_contacts=sorted(bad))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--dt',type=float,default=.0005)
    p.add_argument('--height',type=float,default=0.)
    p.add_argument('--friction',type=float,default=.5)
    p.add_argument('--joint-friction',type=float,default=0.)
    p.add_argument('--mass',type=float,default=.19)
    p.add_argument('--mode',choices=['expert','fixed_wrist'],default='expert')
    p.add_argument('--zero-audit',action='store_true')
    p.add_argument('--empty',action='store_true')
    p.add_argument('--max-time',type=float,default=180.)
    run(**vars(p.parse_args()))
