"""SDK04 serial boundary with synthetic clocks. No ROS, network or device."""
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real import cplus_control as cc
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import rt_advanced, PositionStart
from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import HeightSegment
from ros2.arm_delta_cmd.arm_delta_cmd.position_home import PositionHome, HOME_Q, HOME_XYZ
from ros2.arm_delta_cmd.arm_delta_cmd.cplus_control import SurfaceWalk
from .offline_receiver import receiver


@pytest.mark.parametrize('previous,current,ms,expected', [
    (999995,5,10,True), (999999,1,2,True), (1000000,5,5,True),
    (999999,0,1,False), (999999,1,40,False), (999999,1,0,False),
    (999990,9,None,False), (999999,2,61,False), (5,999995,10,False),
    (804794,4,10,False), (630,629,5,False), (20,20,5,False),
    (999998,3.0,5,False), (50,51,1,True), (999991,999999,8,True),
])
def test_counter_boundary(previous,current,ms,expected):
    assert rt_advanced(previous,current,ms) is expected


def test_sender_during_preset_planning(monkeypatch, capsys):
    # Extrapolated from the last measured frame/timestamp before the 15:42 exit.
    # Actual crossing packets were not recorded.
    first_ns = 1798702766087262003
    first_frame = 804794
    arm = cc.Arm.__new__(cc.Arm)
    arm.pub = arm.seq = arm.data = None
    arm.node = SimpleNamespace(count_publishers=lambda name:int(name==cc.pair.FB))
    pose = cc.home.HOME.tolist()
    now = [first_ns]
    def spin(*args,**kw):
        arm.data = dict(host_ns=now[0],rt_frame=frame[0],valid=True,arm='B',
            position_jog=True,wrist_jog_start=True,control_armed=True,calib_mode='identity',
            controller_state=dict(cur=1,cmd=1,err=0),frame='sdk_base',pose_unit='mm',
            controller_tool=dict(tool_kine=[0.]*6,tool_dyna=cc.pair.TOOL,vel_ratio=10.,acc_ratio=10.),
            tcp_pose=pose,reference_tcp_pose=pose)
    arm.ros = SimpleNamespace(spin_once=spin)
    monkeypatch.setattr(cc.pair,'time',SimpleNamespace(time_ns=lambda:now[0]))
    frame=[0]
    for elapsed in (195070,195310,195320):
        now[0]=first_ns+elapsed*1_000_000
        frame[0]=(first_frame+elapsed)%1_000_000
        arm.sample(.04)
    assert arm.seq==114 and '999864 → 104' in capsys.readouterr().out
    now[0]+=10_000_000
    frame[0]=100
    with pytest.raises(RuntimeError,match='反馈帧号回退.*114 → 100'):
        arm.sample(.04)


def test_startup_and_first_command(monkeypatch):
    clock = SimpleNamespace(monotonic=lambda:next(times),sleep=lambda _:None)
    times = iter(np.arange(100)*.01)
    monkeypatch.setattr(receiver,'time',clock)
    def snapshot(n):
        return dict(rt_frame=n,controller_state=dict(cur=1,cmd=1,err=0),
                    controller_cmd_deg=list(HOME_Q),servo_cmd_deg=list(HOME_Q),q_deg=list(HOME_Q))
    samples=iter(snapshot((999505+i*10)%1_000_000) for i in range(100))
    robot=SimpleNamespace(load_feedback=lambda _:next(samples))
    start=PositionStart(lambda _:cc.home.HOME.tolist())
    receiver.pair_start_reference(robot,1,position_start=start)
    start.observe(snapshot(999997),10.)
    target=list(HOME_Q)
    target[1]+=.001
    start.first_target(target,10.)
    fb=snapshot(2)
    fb['controller_cmd_deg']=target
    assert start.observe(fb,10.005) and start.confirmed


@pytest.mark.parametrize('kind',[HeightSegment,SurfaceWalk,PositionHome])
def test_active_receiver_crossing_and_duplicate(kind):
    segment=kind()
    segment.set_live_anchor(cc.home.HOME)
    if kind==PositionHome:
        pulse=[.01,0.,0.,0.,0.,0.]
    elif kind==HeightSegment:
        pulse=[0.,.02,0.,0.,0.,0.]
    else:
        pulse=[*(-cc.jog.forward(cc.home.HOME)*.02),0.,0.,0.]
    assert segment.accept(segment.prefix+'1:1',pulse,1)
    def tick(frame,now):
        if kind==PositionHome:
            return segment.candidate(HOME_Q,HOME_Q,HOME_XYZ,HOME_XYZ,frame,now)
        return segment.delta(HOME_XYZ,HOME_XYZ,frame,.2,now)
    assert tick(999998,1) is not None
    assert tick(3,5_000_001) is not None
    with pytest.raises(RuntimeError,match='未更新'):
        tick(3,10_000_001)
    with pytest.raises(RuntimeError,match='未更新'):
        tick(2,15_000_001)
