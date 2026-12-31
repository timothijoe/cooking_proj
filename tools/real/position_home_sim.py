"""Offline B-arm return with the recorded right hand held kinematically fixed."""
from collections import deque
import json

import mujoco as mj
import numpy as np

from cooking.real.wuji_air import require
from ros2.arm_delta_cmd.arm_delta_cmd.position_home import (
    HOME_Q, HOME_XYZ, HOLD, PREFIX, STOP, PositionHome, duration_ticks, interpolate)
from .arm_hand_sim import ROOT, home, pose, scene

LAST = ROOT.parent/'recordings/omi_right/cplus_repeat_1798692421723170212.json'
OUT = ROOT/'position_home_01'


def model(start, fingers):
    m,d = scene(None, None, position=True)
    require([m.joint(i).name for i in range(7)] == home.REF['arm_joint_names'],
            '右臂模型关节顺序不匹配')
    require([m.joint(i).name for i in range(7,27)] == home.REF['right_hand']['joint_names'],
            '右手模型关节顺序不匹配')
    d.qpos[:27] = np.r_[np.radians(start), fingers]
    require(np.all(d.qpos[7:27]>=m.jnt_range[7:27,0]) and np.all(d.qpos[7:27]<=m.jnt_range[7:27,1]),
            '手指角度超出模型范围')
    d.ctrl[:] = d.qpos
    mj.mj_forward(m,d)
    return m,d


def preview(start, tcp, fingers):
    """Check the actual joint interpolation before opening the motion publisher."""
    require(np.array_equal(HOME_Q,home.JOINTS) and np.linalg.norm(home.HOME[:3,3]-HOME_XYZ)<1e-6,
            '平掌悬停 01 存档已改变')
    ticks = duration_ticks(start,tcp[:3,3])
    require(home.error(tcp)[2] <= 6., '回位起始朝向差超过 6°')
    m,d = model(start, fingers)
    _,mm,deg = home.error(pose(d),tcp)
    require(mm<.1 and deg<.02, '起点与仿真模型不一致')
    path = np.broadcast_to(fingers,(3,101,20))
    home.check_sweep(path,tcp[:3,:3],tcp_y_mm=tcp[1,3])
    low = np.full(3,np.inf)
    heights = []
    prev = pose(d)
    for tick in range(ticks+1):
        d.qpos[:7] = np.radians(interpolate(start,tick,ticks))
        mj.mj_fwdPosition(m,d)
        a = pose(d)
        require(not d.ncon and np.all(d.qpos[:7]>m.jnt_range[:7,0]+.03)
                and np.all(d.qpos[:7]<m.jnt_range[:7,1]-.03), '回位模型接触或关节接近限位')
        require(np.linalg.norm(a[:3,3]-prev[:3,3])<.049 and abs(a[1,3]-HOME_XYZ[1])<8.45
                and np.linalg.norm(a[:3,3]-tcp[:3,3])<78., '回位模型速度或范围异常')
        heights.append(a[1,3])
        if tick%10==0 or tick==ticks:
            low = np.minimum(low,home.pad_heights(fingers,a))
        prev = a
    require(np.min(low)>home.MIN_HEIGHT_MM, '三指模型净空不足')
    _,mm,deg = home.error(prev)
    require(mm<.1 and deg<.02, '模型终点与存档不一致')
    return dict(points=ticks+1, seconds=ticks/200, pad_min_mm=low.round(3).tolist(),
                delta_y_mm=round(heights[-1]-heights[0],4),
                y_range_mm=np.round([min(heights),max(heights)],4).tolist())


def simulate(row, *, release=None, dropout=None):
    m,d = model(row['q_deg'],row['hand_rad'])
    fixed = d.qpos[7:].copy()
    ref = np.array(row['q_deg'])
    assert np.isclose(m.opt.timestep,.0005)
    delay = deque([ref]*7)  # 35 ms artificial delay, plus actuator response
    path = PositionHome()
    tag = 1000000000
    peak = 0.
    states = []
    previous = pose(d)
    still = 0
    interrupted = None
    for i in range(5000):
        ns = tag+i*5000000
        if i in (release,dropout):
            interrupted = pose(d)[:3,3].copy()
        if i == release:
            require(path.accept(f'{PREFIX}{tag}:{ns}', STOP,ns), '仿真停止帧被拒绝')
        elif i%2==0 and (release is None or i<release) and (dropout is None or i<dropout):
            require(path.accept(f'{PREFIX}{tag}:{ns}', HOLD,ns), '仿真保持帧被拒绝')
        if ns-path.stamp>=60000000:
            path.closed = True
        if not path.closed:
            actual = pose(d)[:3,3]
            cmd = path.candidate(ref,np.degrees(d.qpos[:7]),previous[:3,3],actual,i,ns)
            if cmd is not None:
                saved = d.qpos[:7].copy()
                d.qpos[:7] = np.radians(cmd)
                mj.mj_kinematics(m,d)
                target = pose(d)
                d.qpos[:7] = saved
                mj.mj_forward(m,d)
                if path.allowed(previous[:3,3],actual,target[:3,3],ns):
                    peak = max(peak,np.linalg.norm(target[:3,3]-actual))
                    ref,previous = np.array(cmd),target
                    path.commit()
        delay.append(ref)
        d.ctrl[:7] = np.radians(delay.popleft())
        for _ in range(10):
            d.qfrc_applied[:27] = d.qfrc_bias[:27]
            mj.mj_step(m,d)
            d.qpos[7:] = fixed
            d.qvel[7:] = 0.
            assert not d.ncon and not np.any(d.warning.number)
        mj.mj_forward(m,d)
        a = pose(d)
        _,mm,deg = home.error(a)
        joint = np.max(abs(np.degrees(d.qpos[:7])-HOME_Q))
        states.append(d.qpos.copy())
        still = still+1 if path.closed or (path.done and mm<.25 and deg<.05 and joint<.05) else 0
        if still>=100:
            break
    else:
        raise RuntimeError('仿真未通过到位复核')
    assert np.array_equal(d.qpos[7:],fixed)
    if dropout is None and release is None:
        assert path.done
    else:
        assert not path.done and path.tick<=(release or dropout+12)
    residual = None if interrupted is None else round(float(np.linalg.norm(a[:3,3]-interrupted)),4)
    return dict(elapsed_s=round(d.time,3), commands=path.tick, peak_lead_mm=round(float(peak),4),
                after_interrupt_mm=residual,
                final_mm=round(float(mm),5), final_deg=round(float(deg),6),
                joint_max_deg=round(float(joint),6), contacts=0),np.array(states)


def main():
    row = json.loads(LAST.read_text())[-1]
    tcp = np.array(row['tcp_pose'])
    print(home.report(tcp))
    report = dict(source=LAST.name, preview=preview(row['q_deg'],tcp,row['hand_rad']))
    OUT.mkdir(exist_ok=True)
    for name, opts in [('return',{}),('release',dict(release=800)),('dropout',dict(dropout=800))]:
        report[name],states = simulate(row,**opts)
        np.savez_compressed(OUT/(name+'.npz'),qpos=states,dt=.005)
    print(json.dumps(report,indent=2))
    (OUT/'simulation.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__ == '__main__':
    main()
