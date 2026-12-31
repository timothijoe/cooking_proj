"""Replay a measured low-height X stroke along a fixed horizontal line. No device IO."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.real.omi_wrist_jog import forward
from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_ENVELOPE, in_lane
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import REPEAT_ROUNDS
from .cplus_height_preview import DIGITS, HOME, ROOT, pose, scene


def preview(rows):
    first = [r for r in rows if r['cycle']==1]
    if len(first)<2 or abs(first[-1]['wrist_mm']-5.)>.06:
        raise ValueError('首轮记录不完整')
    m,d = scene()
    d.qpos[:7] = np.radians(first[0]['q_deg'])
    mj.mj_forward(m,d)
    base = d.body('Base_R').xmat.reshape(3,3).copy()
    start = np.array(first[0]['tcp_pose'])
    axis = -forward(start)
    horizontal = forward(HOME)[[0,2]]
    if np.linalg.norm(pose(d)[:3,3]-start[:3,3])>.05:
        raise ValueError('模型与记录起点不一致')
    jac = np.empty((6,m.nv))
    box = m.geom('surface').id
    tips = [m.body('r_'+digit+'_tip').id for digit in DIGITS[1:4]]
    geoms = [i for i,b in enumerate(m.geom_bodyid) if m.geom_contype[i]
             and m.body(b).name.startswith('r_')]
    if not geoms or any(m.geom_dataid[g]<0 for g in geoms):
        raise ValueError('右手碰撞模型缺失')
    vertices = {}
    for g in geoms:
        mesh = m.geom_dataid[g]
        offset = m.mesh_vertadr[mesh]
        vertices[g] = m.mesh_vert[offset:offset+m.mesh_vertnum[mesh]]
    normal = d.geom_xmat[box].reshape(3,3)[:,2].copy()
    min_margin = np.inf
    results = []
    for n in range(REPEAT_ROUNDS):
        drift = radius = 0.
        gap = np.inf
        edge = np.full(3,np.inf)
        for row in first:
            # Repeat measured hand angles and progress, keeping the first wrist
            # height/axis and normalizing endpoint travel to exactly 5 mm.
            progress = 5.*(n+row['wrist_mm']/first[-1]['wrist_mm'])
            target = start[:3,3]+axis*progress
            mj.mj_jacBody(m,d,jac[:3],jac[3:],m.body('r_mount').id)
            change = base@(target-pose(d)[:3,3])*.001
            d.qpos[:7] += np.linalg.lstsq(jac[:,:7],np.r_[change,0.,0.,0.],rcond=1e-6)[0]
            d.qpos[7:27] = row['hand_rad']
            mj.mj_forward(m,d)
            p = pose(d)[:3,3]
            margin = min((d.qpos[:7]-m.jnt_range[:7,0]).min(),(m.jnt_range[:7,1]-d.qpos[:7]).min())
            min_margin = min(min_margin,margin)
            radius = max(radius,np.linalg.norm(p-HOME[:3,3]))
            drift = max(drift,abs(p[1]-start[1,3]))
            if (not in_lane(p,horizontal) or radius>=MANUAL_ENVELOPE-1. or margin<.03
                    or np.linalg.norm(p-target)>.02 or d.ncon):
                raise RuntimeError(f'第 {n+1} 轮，模型姿态、关节、碰撞或工作空间检查失败')
            local = (d.xpos[tips]-d.geom_xpos[box])@d.geom_xmat[box].reshape(3,3)
            edge = np.minimum(edge,np.min(m.geom_size[box,:2]-abs(local[:,:2]),axis=1)*1000)
            # Minimum projection on the infinite top plane is a lower bound
            # on clearance from the box, including beyond its finite edges.
            low = min((d.geom_xpos[g]-d.geom_xpos[box])@normal +
                      (v@(d.geom_xmat[g].reshape(3,3).T@normal)).min()
                      for g,v in vertices.items())
            gap = min(gap,1000*(low-m.geom_size[box,2]))
        results.append(dict(round=n+1,travel_mm=float((p-start[:3,3])@axis),
                            peak_y_drift_mm=drift,radius_mm=radius,
                            plane_gap_mm=gap,tip_edge_margins_mm=edge.tolist()))
    return dict(source_seconds=(first[-1]['host_ns']-first[0]['host_ns'])*1e-9,
                start_height_mm=start[1,3]-HOME[1,3], samples=len(first)*len(results),
                joint_margin_deg=np.degrees(min_margin),rounds=results)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record',type=Path,default=ROOT.parent/'recordings/omi_right/control_surface_x_1798698247200331394.json')
    args = parser.parse_args()
    result = preview(json.loads(args.record.read_text()))
    out = ROOT/'cplus_height_01'/f'repeat_{args.record.stem}.json'
    out.parent.mkdir(exist_ok=True,parents=True)
    out.write_text(json.dumps(dict(source=args.record.name,**result),indent=2))
    print(out, result['samples'],result['joint_margin_deg'])
    for row in result['rounds']:
        print(row['round'],round(row['travel_mm'],3),round(row['plane_gap_mm'],3),np.round(row['tip_edge_margins_mm'],2))
