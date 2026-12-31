"""Offline vertical C+ sweep with the recorded wrist and a finite, undeformed sponge.

Geometric intersections past the first touch are diagnostic only. No SDK, ROS
publisher, joint targets on disk, contact force model or motion entry point.
"""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree

import mujoco as mj
import numpy as np

from .retreat5_sim import ROOT, SCENE, pose
from cooking.real.flat_home import HOME, error
from cooking.real.hand_clearance import pad_heights

DIGITS = ('thumb','index_finger','middle_finger','ring_finger','pinky')


def scene():
    xml = ElementTree.parse(SCENE)
    xml.find('option').set('integrator','implicitfast')
    for node in xml.findall('.//*[@file]'):
        node.set('file',str((SCENE.parent/node.get('file')).resolve()))
    key = xml.find('keyframe/key')
    key.set('qpos',' '.join(key.get('qpos').split()[:54]))
    world = xml.find('worldbody')
    grid = world.find("flexcomp[@name='sponge']")
    half = (np.fromstring(grid.get('count'),sep=' ')-1)*np.fromstring(
        grid.get('spacing'),sep=' ')/2+float(grid.get('radius'))
    world.remove(grid)
    ElementTree.SubElement(world,'geom',name='surface',type='box',
        size=' '.join(map(str,half)),pos=grid.get('pos'),quat=grid.get('quat'),
        contype='0',conaffinity='0')
    m = mj.MjModel.from_xml_string(ElementTree.tostring(xml.getroot(),encoding='unicode'))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0)
    return m,d


def preview(rows, down=70., *, centered=False):
    m,d = scene()
    row = rows[-1]
    d.qpos[:27] = np.r_[np.radians(row['q_deg']),row['hand_rad']]
    mj.mj_forward(m,d)
    start = pose(d)
    if error(start,np.array(row['tcp_pose']))[1]>.05 or abs(start[1,3]-HOME[1,3]-row['height_mm'])>.05:
        raise ValueError('归档起点与模型不符')
    depth = HOME[1,3]-start[1,3]
    if not 0<=depth<down<=70:
        raise ValueError('仅从标准高度以下的调高记录预览到总降幅 70 mm 内')
    rot = d.body('Base_R').xmat.reshape(3,3).copy()
    geoms = {s:[] for s in (*DIGITS,'wrist')}
    for i,body in enumerate(m.geom_bodyid):
        if not m.geom_contype[i]:
            continue
        name = m.body(body).name
        for digit in geoms:
            if name.startswith('r_'+digit):
                geoms[digit].append(i)
    if not all(geoms.values()):
        raise ValueError('模型缺少右手碰撞体')
    box = m.geom('surface').id
    rotation = d.geom_xmat[box].reshape(3,3).copy()
    tips = np.array([d.body('r_'+s+'_tip').xpos for s in DIGITS[1:4]])
    xy = ((tips-d.geom_xpos[box])@rotation)[:,:2]
    shift = (xy.max(0)+xy.min(0))/2 if centered else np.zeros(2)
    adjust = rotation[:,:2]@shift
    m.geom_pos[box] += adjust
    mj.mj_forward(m,d)
    margins = np.min(m.geom_size[box,:2]-abs(xy-shift),axis=1)*1000
    # Cross-check the collision queries with the lowest mesh vertex whose
    # projection lies inside the finite footprint (edges can encounter it first).
    vertex = {}
    for digit,ids in geoms.items():
        for i in ids:
            mesh = m.geom_dataid[i]
            offset = m.mesh_vertadr[mesh]
            verts = m.mesh_vert[offset:offset+m.mesh_vertnum[mesh]]
            points = (d.geom_xpos[i]-d.geom_xpos[box]+verts@d.geom_xmat[i].reshape(3,3).T)@rotation
            interior = points[(abs(points[:,:2])<=m.geom_size[box,:2]).all(axis=1)]
            if interior.size:
                hit = depth+(interior[:,2].min()-m.geom_size[box,2])*1000
                vertex[digit] = min(hit,vertex.get(digit,np.inf))
    jac = np.empty((6,m.nv))
    first = {}
    samples = []
    lateral = angle = 0.
    for target in np.linspace(depth,down,int(np.ceil((down-depth)*10))+1):
        dy = HOME[1,3]-target-pose(d)[1,3]
        mj.mj_jacBody(m,d,jac[:3],jac[3:],m.body('r_mount').id)
        d.qpos[:7] += np.linalg.lstsq(jac[:,:7],np.r_[rot[:,1]*dy*.001,0.,0.,0.],rcond=1.e-6)[0]
        mj.mj_forward(m,d)
        p = pose(d)
        if (np.min(d.qpos[:7]-m.jnt_range[:7,0])<.03 or np.min(m.jnt_range[:7,1]-d.qpos[:7])<.03
                or d.ncon or abs(HOME[1,3]-p[1,3]-target)>.01):
            raise RuntimeError(f'模型接触、关节余量或跟随异常，下降 {target:.2f} mm')
        lateral = max(lateral,np.linalg.norm((p-start)[[0,2],3]))
        angle = max(angle,error(p,start)[2])
        for digit,ids in geoms.items():
            if digit not in first and any(mj.mj_geomDistance(m,d,i,box,.01,None)<-1e-8 for i in ids):
                first[digit] = round(float(target),3)
        heights = pad_heights(d.qpos[7:27],p)
        samples.append([target,*heights])
    stop = [i for i in range(1,len(rows)) if rows[i-1]['velocity_mm_s']<0 and rows[i]['velocity_mm_s']==0]
    return dict(recorded_depth_mm=depth,remaining_travel_mm=down-depth,
                virtual_sponge_shift_mm=(adjust*1000).tolist(),tip_edge_margins_mm=margins.tolist(),
                vertex_depth_mm=vertex,
                additional_drop_after_stop_mm=(rows[stop[-1]]['height_mm']-row['height_mm'] if stop else None),
                first_intersection_depth_mm=first,initial_model_gaps_mm=samples[0][1:],
                final_plane_gaps_mm=samples[-1][1:],points=len(samples),max_horizontal_mm=lateral,
                max_rotation_deg=angle,depth_mm=down,
                note='Archived geometry only. Negative gap is plane overlap, not compression or force.')



def simulate(rows, mode, delay=11, manual_speed=2.):
    """Position actuator model with artificial delay. Freeze the measured C+ fingers."""
    from collections import deque
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import DOWN_MM
    manual = mode.startswith('manual-')
    case = mode
    mode = mode.removeprefix('manual-')
    if mode not in ('air','approach','release','dropout'):
        raise ValueError(mode)
    m,d = scene()
    row = rows[-1]
    d.qpos[:27] = np.r_[np.radians(row['q_deg']),row['hand_rad']]
    q0 = d.qpos.copy()
    d.ctrl[:54] = q0[:54]
    mj.mj_forward(m,d)
    initial = pose(d)
    ref = mj.MjData(m)
    ref.qpos[:]=q0
    mj.mj_forward(m,ref)
    jac=np.empty((6,m.nv))
    up=d.body('Base_R').xmat.reshape(3,3)[:,1].copy()
    cached=deque([q0[:7].copy() for _ in range(delay)])
    depth=lambda data:HOME[1,3]-pose(data)[1,3]
    min_gap=pad_heights(row['hand_rad'],row['tcp_pose']).min()
    contact_depth=depth(d)+min_gap
    # Hypothetical 3 mm pre-contact gap. Never a live command.
    goal=(DOWN_MM-.2 if manual else 70.) if mode=='air' else contact_depth-3.
    stop_depth=None
    samples=[]
    v=0.
    phase='down'
    pause=0
    for tick in range(30000):
        old=depth(ref)
        if phase=='down':
            if mode in ('release','dropout') and old>=55.:
                stop_depth=depth(d)
                phase='coast'
            elif old>=goal-1e-6:
                phase='coast'
                stop_depth=depth(d)
            else:
                cap=.3 if mode!='air' and old>=contact_depth-8. else 2.
                if manual:
                    cap=manual_speed
                    v=min(cap,v+.05)
                else:
                    v=np.clip(cap,v-.05,v+.05)
        if phase=='coast':
            pause+=1
            if mode!='dropout' or pause>12:
                v=0.
            if pause>100:
                if mode!='air':
                    break
                phase='rise'
        if phase=='rise':
            v=max(-2.,v-.05)
            if old<=1e-6:
                v=0.
                phase='rest'
                pause=0
        if phase=='rest':
            pause+=1
            if pause>100:
                break
        dy=-np.clip(v*.005,-old,goal-old)
        if abs(dy)>1e-12:
            mj.mj_jacBody(m,ref,jac[:3],jac[3:],m.body('r_mount').id)
            ref.qpos[:7]+=np.linalg.lstsq(jac[:,:7],np.r_[up*dy*.001,0.,0.,0.],rcond=1e-6)[0]
            mj.mj_fwdPosition(m,ref)
        cached.append(ref.qpos[:7].copy())
        d.ctrl[:7]=cached.popleft()
        for _ in range(10):
            d.qfrc_applied[:27]=d.qfrc_bias[:27]
            mj.mj_step(m,d)
            d.qpos[7:]=q0[7:]
            d.qvel[7:]=0.
            if d.ncon or np.any(d.warning.number):
                raise RuntimeError('空场模型发生碰撞或数值异常')
        mj.mj_forward(m,d)
        p=pose(d)
        margin=min((d.qpos[:7]-m.jnt_range[:7,0]).min(),(m.jnt_range[:7,1]-d.qpos[:7]).min())
        if margin<=.03:
            raise RuntimeError('关节余量不足')
        samples.append([d.time,depth(ref),depth(d),np.linalg.norm((p-initial)[[0,2],3]),
                        np.linalg.norm((pose(ref)-p)[:3,3]),np.degrees(margin),v])
    else:
        raise RuntimeError('超时')
    trace=np.array(samples)
    idx=trace[:,2].argmax()
    lowest=trace[idx,2]
    return dict(case=case, artificial_delay_ms=5*delay, seconds=d.time, depth_mm=lowest,
                gap_if_surface_higher_mm=None if mode=='air' else
                {str(rise):contact_depth-lowest-rise for rise in (0,1,2,3,5)},
                post_stop_mm=lowest-stop_depth, end_depth_mm=trace[-1,2],
                max_xz_drift_mm=trace[:,3].max(),max_tracking_gap_mm=trace[:,4].max(),
                min_joint_margin_deg=trace[:,5].min(),
                predicted_gap_mm=None if mode=='air' else contact_depth-lowest),trace


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record',type=Path)
    parser.add_argument('--simulate',choices=('air','approach','release','dropout','manual-air','manual-release','manual-dropout'))
    parser.add_argument('--centered',action='store_true',help='仅在几何预览中将海绵中心移到三指投影中心')
    parser.add_argument('--manual-speed',type=float,choices=(.3,1.,2.),default=2.)
    args = parser.parse_args()
    src = args.record or max((ROOT.parent/'recordings/omi_right').glob('control_height_*.json'))
    rows = json.loads(src.read_text())
    if args.centered and args.simulate:
        parser.error('--centered 只用于几何预览')
    result = preview(rows,centered=args.centered)
    out = ROOT/'cplus_height_01'/f'preview70_{src.stem}.json'
    out.parent.mkdir(exist_ok=True,parents=True)
    if args.centered:
        out=out.with_stem(out.stem+'_centered')
    if args.simulate:
        result,trace=simulate(rows,args.simulate,manual_speed=args.manual_speed)
        out=out.with_stem(out.stem+'_'+args.simulate)
        if args.simulate.startswith('manual-'):
            result['manual_speed_mm_s']=args.manual_speed
            out=out.with_stem(out.stem+f'_v2_{args.manual_speed}')
        np.savez_compressed(out.with_suffix('.npz'),trace=trace)
    out.write_text(json.dumps(dict(source=src.name,**result),indent=2))
    print(out.read_text())
