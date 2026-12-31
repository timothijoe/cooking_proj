"""Offline MuJoCo B-arm position follow and C+ hand exchange. No device IO."""
import json
from collections import deque
import numpy as np
import mujoco as mj

from cooking.real.omi_wrist_jog import forward
from cooking.real.hand_clearance import pad_heights
from cooking.real.poses.cplus import CPLUS_RAD
from cooking.sim2real.cplus_position import DT, HALF, Exchange
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import CM_LEAD, LIVE_RADIUS
from .arm_hand_sim import scene, paths, pose, ROOT, home

SOURCE = ROOT.parent/'recordings/omi_right/position_live_wrist_1798690790710978642.json'
DEST = ROOT/'cplus_position_x_01'


def load():
    row = json.loads(SOURCE.read_text())[-1]
    tcp = np.array(row['tcp_pose'])
    back = -forward(tcp)
    plan, peak = paths(2*HALF, rotation=tcp[:3,:3], back=back)
    return row, back, plan, peak


def simulate(case, setup, *, delay=7, cycles=1, cancel=None):
    row, back, table, peak = setup
    m,d = scene(None,None,position=True)
    d.qpos[:7] = np.deg2rad(row['q_deg'])
    d.ctrl[:] = d.qpos
    mj.mj_forward(m,d)
    start = pose(d)
    if home.error(start,np.array(row['tcp_pose']))[1] > .01:
        raise ValueError('存档与场景不一致')
    anchor = np.array(row['envelope_anchor_mm'])
    if np.linalg.norm(start[:3,3]+back*2*HALF*cycles-anchor) >= LIVE_RADIUS:
        raise ValueError('目标超出连续档范围')
    init = d.qpos.copy()
    rot = d.body('Base_R').xmat.reshape(3,3).copy()
    tips = [m.body('r_'+s+'_finger_tip').id for s in ('index','middle','ring')]
    tip0 = d.xpos[tips].copy()
    jac = np.empty((6,m.nv))
    arm = init[:7].copy()
    queue = deque([arm.copy() for _ in range(delay)])
    task = Exchange(table)
    prev = actual = error = slip = speed = finger_speed = 0.
    old = task.hand.copy()
    trace, qs, heights, controls = [], [], [], []
    tip_base = along = np.zeros(3)
    next_press = 40
    finished = None
    for i in range(1000*cycles+100):
        rb = cancel is None or i < cancel
        x = next_press <= i < next_press+16
        before = task.cycles
        task.update(rb,x,actual,error)
        if task.busy and task.tick == 1:
            tip_base = along.copy()
        if task.cycles > before:
            if task.cycles < cycles:
                next_press = i+50
            else:
                finished = i
        if task.cancelled and finished is None:
            finished = i
        step = task.reference-prev
        speed = max(speed,abs(step)/DT)
        # Hand targets are held for two wrist ticks (100 Hz versus 200 Hz).
        if i%2 == 0 and not task.cancelled:
            finger_speed = max(finger_speed,np.rad2deg(abs(task.hand-old).max())/(2*DT))
            old = task.hand.copy()
        prev = task.reference
        if step:
            mj.mj_jacBody(m,d,jac[:3],jac[3:],m.body('r_mount').id)
            arm += np.linalg.lstsq(jac[:,:7],np.r_[rot@back*step*.001,0.,0.,0.],rcond=1e-6)[0]
        queue.append(arm.copy())
        d.ctrl[:7] = queue.popleft()
        d.ctrl[7:27] = old
        for _ in range(round(DT/m.opt.timestep)):
            d.qfrc_applied[:27] = d.qfrc_bias[:27]
            mj.mj_step(m,d)
            d.qpos[27:] = init[27:]
            d.qvel[27:] = 0.
            if d.ncon or np.any(d.warning.number):
                raise RuntimeError(f'刚体接触或数值警告 {d.time:g} s')
        mj.mj_forward(m,d)
        p = pose(d)
        delta = p[:3,3]-start[:3,3]
        actual = delta@back
        cross = np.linalg.norm(delta-actual*back)
        gap = np.linalg.norm(task.reference*back-delta)
        angle = home.error(p,start)[2]
        error = np.rad2deg(abs(d.qpos[7:27]-old).max())
        xyz = (d.xpos[tips]-tip0)@rot*1000
        along = xyz@back
        support = [1,2] if task.stage==0 else [0]
        if task.busy and task.tick:
            slip = max(slip,abs(along[support]-tip_base[support]).max())
        if i%4 == 0:
            heights.append(pad_heights(d.qpos[7:27],p))
        if not (gap<=CM_LEAD and cross<.6 and angle<.15 and speed<=10. and finger_speed<=27.):
            raise RuntimeError(f'轨迹检查失败 {i=} {gap=} {cross=} {angle=} {speed=} {finger_speed=}')
        if (np.any(d.qpos[:27]<=m.jnt_range[:27,0]+.03) or np.any(d.qpos[:27]>=m.jnt_range[:27,1]-.03)
                or np.any(arm<=m.jnt_range[:7,0]+.03) or np.any(arm>=m.jnt_range[:7,1]-.03)):
            raise RuntimeError('关节限位')
        trace.append([d.time,task.stage,task.phase,task.reference,actual,gap,cross,angle,error,
                      *along,*xyz[:,1],delta[1],x,rb,task.busy])
        qs.append(d.qpos.copy())
        controls.append(np.r_[arm, old])
        if finished is not None and i >= finished+60:
            break
    if finished is None or (cancel is None and task.cycles != cycles):
        raise RuntimeError('未完成预期循环')
    a = np.asarray(trace)
    if not task.cancelled:
        np.testing.assert_allclose(task.hand,CPLUS_RAD,atol=1e-10)
        np.testing.assert_allclose(along,cycles*5.,atol=.15)
        if slip > .4 or abs(actual-cycles*5.)>.06:
            raise RuntimeError('支撑指漂移或腕部终点超差')
    np.savez_compressed(DEST/(case+'.npz'), samples=a, qpos=qs, controls=controls)
    return dict(cycles=task.cycles, cancelled=task.cancelled, duration_s=(finished-39)*DT,
                travel_after_release_mm=float(actual-a[cancel-1,4]) if task.cancelled else None,
                injected_delay_ms=delay*DT*1000, wrist_mm=actual, delta_xyz_mm=delta.tolist(),
                peak_tracking_mm=max(a[:,5]), peak_off_axis_mm=max(a[:,6]),
                peak_angle_deg=max(a[:,7]), peak_height_mm=max(abs(a[:,15])),
                max_finger_error_deg=max(a[:,8]), peak_finger_change_deg=peak,
                peak_finger_target_deg_s=finger_speed, peak_wrist_target_mm_s=speed,
                final_cplus_error_deg=np.rad2deg(abs(d.qpos[7:27]-CPLUS_RAD).max()),
                min_pad_height_mm=np.min(heights,axis=0).tolist(), tip_travel_mm=along.tolist(),
                peak_tip_lift_mm=np.max(a[:,12:15],axis=0).tolist(),support_drift_mm=slip, contacts=0)


def main():
    DEST.mkdir(exist_ok=True)
    setup = load()
    results = dict(source=SOURCE.name,back=setup[1].tolist())
    for case,params in [('one',{}),('two',dict(cycles=2)),('slow',dict(delay=10)),('release',dict(cancel=155))]:
        results[case]=simulate(case,setup,**params)
        print(case, results[case],flush=True)
    (DEST/'report.json').write_text(json.dumps(results,indent=2))


if __name__ == '__main__':
    main()
