"""Offline only: real B-arm settings and C+ gait in the free-space V6 model."""
import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from cooking.real.arm_stiffness import PROJECT_K, check_backup, review, check_unloaded
from cooking.real import flat_home as home
from cooking.real.fingers_only import CPLUS_RAD, Model, palm_rotation, check_sweep
from cooking.real.wuji_cycle import ease
from .retreat5_sim import ROOT, SCENE, pose

DEST=ROOT/'arm_hand_k_01'
BACKUP=ROOT.parent/'recordings/omi_right/b_kd_1798634072699253767.json'


def paths(distance):
    q=np.asarray(CPLUS_RAD)
    model=Model()
    palm=palm_rotation(home.HOME[:3,:3])
    result=np.tile(q,(2,101,1))
    for stage in (0,1):
        for j in range(101):
            u=np.clip((j-20)/60.,0.,1.)
            rise=ease(j/20)-ease((j-80)/20)
            for i in (1,2,3):
                active=(i==1)==(stage==0)
                sl=slice(4*i,4*i+4)
                z=(1 if i==1 else -1)*(u if stage==0 else 1-u)*distance/2
                shift=np.array([0.,3.*rise if active else 0.,z])
                length=np.linalg.norm(shift)
                if length>1.e-8:
                    model.toward_wrist=palm.T@shift/length
                    a=model.step(i,q[sl],length)
                    offset=palm@(model.fk(i,a)-model.fk(i,q[sl]))
                    if np.linalg.norm(offset-shift)>.025:
                        raise ValueError('指端逆解偏差')
                    result[stage,j,sl]=a
    np.testing.assert_allclose(result[0,-1],result[1,0],atol=1e-8)
    np.testing.assert_array_equal(result[-1,-1],q)
    peak=float(np.degrees(abs(result-q)).max())
    if peak>=8.:
        raise ValueError(f'手指最大变化 {peak:.3f}° 达到原 8° 规划限制')
    check_sweep(np.concatenate([np.tile(q,(1,101,1)),result]),home.HOME[:3,:3])
    return result,peak


def scene(k,damping):
    # Omit the deformable sponge in air. Check height against its original plane.
    tree=ET.parse(SCENE)
    for item in tree.findall('.//*[@file]'):
        item.set('file',str(SCENE.parent/item.get('file')))
    world=tree.find('worldbody')
    world.remove(world.find('flexcomp'))
    key=tree.find('keyframe/key')
    key.set('qpos',' '.join(key.get('qpos').split()[:54]))
    for i,act in enumerate(list(tree.find('actuator'))[:7]):
        # Linear spring model in radians. No vendor firmware emulation.
        act.set('kp',str(np.degrees(k[i])))
        act.set('kv',str(np.degrees(damping[i])))
    m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0)
    d.qpos[:27]=np.r_[np.radians(home.JOINTS),CPLUS_RAD]
    d.ctrl[:54]=d.qpos[:54]
    mj.mj_forward(m,d)
    return m,d


def simulate(name,k,damping,mm,rounds,plan, *, settle_s=2.):
    fingers,peak=plan
    m,d=scene(k,damping)
    start=pose(d)
    initial=d.qpos.copy()
    assert home.error(start)[1]<.01 and np.isclose(m.opt.timestep,.0005)
    rot=d.body('Base_R').xmat.reshape(3,3).copy()
    tips=[m.body('r_'+n+'_finger_tip').id for n in ('index','middle','ring')]
    xyz0=d.xpos[tips].copy()
    jac=np.empty((6,m.nv))
    arm=initial[:7].copy()
    log=[]
    qs=[]
    checks=[]
    settling=[]
    min_height=np.inf
    drift=0.
    vmax=0.
    previous=d.ctrl[7:27].copy()
    def advance(stage,phase,dz,anchor=None):
        nonlocal min_height, drift, previous, vmax
        mj.mj_jacBody(m,d,jac[:3],jac[3:],m.body('r_mount').id)
        dq=np.linalg.lstsq(jac[:,:7],np.r_[rot[:,2]*dz*.001,0.,0.,0.],rcond=1e-6)[0]
        arm[:]+=dq
        # In the traverse, phase follows actual wrist progress, not elapsed time.
        q=min(99,int(phase))
        target=fingers[stage,q]+(phase-q)*(fingers[stage,q+1]-fingers[stage,q])
        d.ctrl[:27]=np.r_[arm,target]
        vmax=max(vmax,np.max(abs(target-previous))/.005)
        previous=target
        for _ in range(10):
            d.qfrc_applied[:27]=d.qfrc_bias[:27]
            mj.mj_step(m,d)
            d.qpos[27:54]=initial[27:54]
            d.qvel[27:54]=0.
            if d.ncon or np.any(d.warning.number):
                raise RuntimeError(f'接触或数值警告 {d.time:g}')
        mj.mj_forward(m,d)
        a=pose(d)
        if np.any(d.qpos[:27] <= m.jnt_range[:27,0]+.03) or np.any(d.qpos[:27]>=m.jnt_range[:27,1]-.03):
            raise ValueError('关节接近限位')
        delta=a[:3,3]-start[:3,3]
        xyz=(d.xpos[tips]-xyz0)@rot*1000
        if anchor is not None:
            support=[1,2] if stage==0 else [0]
            drift=max(drift,abs(xyz[support,2]-anchor[support,2]).max())
        if len(log)%10==0:
            min_height=min(min_height,home.pad_heights(d.qpos[7:27],a).min())
        qs.append(d.qpos.copy())
        log.append(np.r_[d.time,stage,phase,delta,xyz.ravel(),np.degrees(abs(d.qpos[7:27]-target)).max()])
        return xyz
    for _ in range(100):
        xyz=advance(0,0.,0.)
    for half in range(rounds*2):
        stage=half%2
        anchor=xyz.copy()
        for j in range(1,101):
            advance(stage,j*.2,0.,anchor)
        z0=pose(d)[2,3]
        count=int(np.ceil(mm*.5*1.875/.005))
        phase=20.
        for j in range(1,count+1):
            dz=mm*.5*(ease(j/count)-ease((j-1)/count))
            measured=pose(d)[2,3]-z0
            phase=max(phase,20+60*np.clip(measured/(mm*.5),0.,1.))
            advance(stage,phase,dz,anchor)
        goal=start.copy()
        goal[2,3]+=(half+1)*mm*.5
        # Hold the wrist command, keep following measured motion, and require
        # a continuous 600 ms in tolerance before lowering (default limit 2 s).
        ok=0
        for j in range(round(settle_s*200)):
            measured=pose(d)[2,3]-z0
            phase=max(phase,20+60*np.clip(measured/(mm*.5),0.,1.))
            advance(stage,phase,0.,anchor)
            _,residual,angle=home.error(pose(d),goal)
            ok=ok+1 if residual<=.25 and angle<=.12 else 0
            if ok>=120:
                break
        else:
            raise ValueError(f'第 {half+1} 个半步复核失败，位置差 {residual:.3f} mm，角度差 {angle:.3f}°，禁止落指')
        checks.append(round(float(residual),4))
        settling.append((j+1)/200)
        for j in range(1,61):
            advance(stage,phase+(80-phase)*ease(j/60),0.,anchor)
        for j in range(1,101):
            advance(stage,80+j*.2,0.,anchor)
        for _ in range(60):
            xyz=advance(stage,100.,0.,anchor)
    a=np.array(log)
    np.savez_compressed(DEST/(name+'.npz'),samples=a,qpos=qs)
    return dict(half_error_mm=checks,settling_s=settling,mm=mm,rounds=rounds,k=list(k),d=list(damping),duration_s=float(d.time),
                wrist_mm=float(a[-1,5]),tips_mm=xyz[:,2].tolist(),max_support_slip_mm=float(drift),
                height_change_mm=float(abs(a[:,4]).max()),min_clearance_mm=float(min_height),
                max_finger_change_deg=peak,peak_reference_dps=float(np.degrees(vmax)),
                final_hand_deg=float(a[-1,-1]),contacts=0)


def main():
    DEST.mkdir(exist_ok=True)
    b=json.loads(BACKUP.read_text())
    check_backup(b)
    r=review(b['latest_feedback'])
    try:
        check_unloaded(r)
    except RuntimeError as exc:
        r['blocked']=str(exc)
    (DEST/'profile.json').write_text(json.dumps(r,ensure_ascii=False,indent=2))
    report={}
    for mm in (5,10):
        try:
            plan=paths(mm)
        except (RuntimeError,ValueError) as exc:
            report[str(mm)]={'rejected':str(exc)}
            print(mm,exc,flush=True)
            continue
        for rounds in ([1,2] if mm==5 else [1]):
            for label,k in (('original',b['joint_k']),('default',PROJECT_K)):
                name=f'{label}_{rounds}x{mm}'
                try:
                    report[name]=simulate(name,k,b['joint_d'],mm,rounds,plan)
                except (RuntimeError,ValueError) as exc:
                    report[name]={'rejected':str(exc)}
                print(name,report[name],flush=True)
        if 'rejected' in report[f'original_1x{mm}']:
            # Sensitivity check only. This does not affect the robot watchdog.
            name = f'original_long_wait_1x{mm}'
            try:
                report[name]=simulate(name,b['joint_k'],b['joint_d'],mm,1,plan,settle_s=5.)
            except (RuntimeError,ValueError) as exc:
                report[name]={'rejected':str(exc)}
    (DEST/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
