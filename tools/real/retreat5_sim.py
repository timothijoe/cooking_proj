"""Offline B-arm/MuJoCo replay of the same controller, using archived measurements."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.real import flat_home as home
from cooking.real.wuji_mount import FLANGE_FROM_HAND
from .arm_tracking_replay import FILES, OUT, integrate, recording

ROOT = Path(__file__).resolve().parents[2] / 'local/research/experiments'
SCENE = ROOT / 'flat_hover_01/simulation/v6.xml'
CAPTURE = ROOT / 'flat_hover_c10_01/init_1924.json'


def load(kind):
    data = json.loads(CAPTURE.read_text())
    data['arm'] = recording(kind)[0]
    model = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, d, model.key('flat_hover_01').id)
    assert [model.joint(i).name for i in range(7,27)] == home.REF['right_hand']['joint_names']
    d.qpos[:27] = np.r_[np.radians(data['arm']['q_deg']), data['hand_rad']]
    d.ctrl[:54] = d.qpos[:54]
    mj.mj_forward(model, d)
    return model, d, data


def pose(d):
    base, mount = d.body('Base_R'), d.body('r_mount')
    r = base.xmat.reshape(3,3).T
    p = np.eye(4)
    p[:3,3] = 1000*r@(mount.xpos-base.xpos)
    p[:3,:3] = r@mount.xmat.reshape(3,3)@FLANGE_FROM_HAND.T
    return p


def simulate(kind='trip', delay_ticks=0):
    m, d, data = load(kind)
    suffix = {0:'', 13:'_delay'}.get(delay_ticks, f'_delay_{delay_ticks}')
    dest = OUT/('mujoco_'+kind+suffix)
    queue = [np.zeros(6)]*delay_ticks
    ref = np.array(data['arm']['reference_tcp_pose'])
    start = pose(d)
    delta = home.error(start, np.asarray(data['arm']['tcp_pose']))
    assert delta[1] < .01 and delta[2] < .01
    rot = d.body('Base_R').xmat.reshape(3,3).copy()
    np.testing.assert_allclose(rot[:,1], [0,0,1], atol=1e-7)
    dt = m.opt.timestep
    assert np.isclose(dt,.0005)
    # Feed 10 Hz wire increments to a 200 Hz differential IK approximation.
    # Only arm joints use simulated servos. Hand and left side are constrained.
    initial = d.qpos.copy()
    target = d.qpos[:7].copy()
    jac = np.empty((6,m.nv))
    task = (home.RoundTrip if kind=='trip' else home.Return)(start, 0., reference=ref)
    peak_lag = 0.
    history = []
    positions = []
    commands = []
    turn = None
    heights = []
    margin = np.inf
    for k in range(301):
        now = k/home.RATE
        p = pose(d)
        before = kind=='trip' and task.outbound
        leg = task.leg if kind=='trip' else task
        cmd = np.array(home.ZERO if k==0 else task.tick(p,now,reference=ref))
        peak_lag = max(peak_lag,leg.path.lag)
        if before and not task.outbound:
            turn = now
        commands.append(cmd)
        if task.done:
            break
        ref = integrate(ref,cmd)
        queue.append(cmd)
        cmd = queue.pop(0)
        v = rot @ cmd[:3] * home.RATE / 1000
        w = rot @ np.radians(cmd[3:]) * home.RATE
        for j in range(20):
            mj.mj_jacBody(m,d,jac[:3],jac[3:],m.body('r_mount').id)
            dq, _, rank, _ = np.linalg.lstsq(jac[:,:7],np.r_[v,w],rcond=1e-6)
            assert rank == 6 and np.linalg.cond(jac[:,:7]) < 40.
            target += .005*dq
            d.ctrl[:7] = target+d.qfrc_bias[:7]/m.actuator_gainprm[:7,0]
            for _ in range(10):
                mj.mj_step(m,d)
                d.qpos[7:54] = initial[7:54]
                d.qvel[7:54] = 0
                if np.any(d.contact.geom>0):
                    raise RuntimeError(f'模型检测到刚体接触，t={d.time:.3f}')
            mj.mj_forward(m,d)
            for values in (d.ctrl[:7],d.qpos[:7]):
                margin = min(margin, min(values-m.jnt_range[:7,0]), min(m.jnt_range[:7,1]-values))
            assert margin > .03 and not any(d.warning.number)
            actual = pose(d)
            travel, _, angle = home.error(start,actual)
            _, mm, deg = home.error(actual)
            history.append([d.time,*travel[:3],angle,mm,deg])
            if j == 19:
                heights.append(home.pad_heights(d.qpos[7:27],actual))
            positions.append(d.qpos[:54].copy())
    h = np.array(history)
    qs = np.array(positions)
    assert task.done and home.arrived(p)
    assert not np.any(qs[:,7:54] != initial[7:54])
    stats = dict(model=mj.__version__, duration_s=h[-1,0], turn_s=turn,
                 record=FILES[kind], hand_record=CAPTURE.name, delay_ticks=delay_ticks,
                 peak_added_lag_mm=peak_lag, start_mm=start[:3,3].tolist(),
                 final_position_error_mm=h[-1,5], final_angle_error_deg=h[-1,6],
                 peak_joint_motion_deg=np.degrees(abs(qs[:,:7]-initial[:7])).max(),
                 joint_margin_deg=np.degrees(margin), fixed_finger_change_deg=0.,
                 minimum_pad_heights_mm=np.min(heights,axis=0).tolist(), model_rigid_contacts=0)
    if kind == 'trip':
        assert turn is not None and h[-1,5] <= .25
        assert np.all((h[:,3] > -1.) & (h[:,3] < 5.4))
        assert np.max(np.linalg.norm(h[:,1:3],axis=1)) < 1. and h[:,4].max() < .35
        out = h[:,0] <= turn+1e-7
        assert abs(h[out,3][-1]-5.) < .25 and np.max(abs(h[out,2])) < .25
        stats.update(direction_world=rot[:,2].tolist(), peak_retreat_mm=h[:,3].max(),
                     settled_retreat_mm=h[out,3][-1],
                     outbound_peak_height_change_mm=np.max(abs(h[out,2])),
                     outbound_peak_side_change_mm=np.max(abs(h[out,1])))
    dest.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(dest/'run.npz', qpos=qs, samples=h, increments=commands)
    (dest/'report.json').write_text(json.dumps(stats,indent=2)+'\n')
    print(json.dumps(stats,indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--home', action='store_true')
    parser.add_argument('--delay-ticks', type=int, choices=range(21), default=0)
    args = parser.parse_args()
    simulate('home' if args.home else 'trip',args.delay_ticks)
