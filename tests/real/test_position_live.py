"""Offline exercise of the hand-held input, heartbeat protocol and fixed travel envelope."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from cooking.real import live_wrist as live, omi_wrist_jog as jog
from cooking.real.poses import right_standard
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import PositionSegment, CM_LABEL, LIVE_LABEL


class Pad:
    def __init__(self):
        self.axes = {4:0.}
        self.buttons = {}
        self.button_events = []
        self.error = ''
        self.connected = True

    def poll(self):
        return self.connected


def test_live_trigger_reversal_and_release():
    stick, pad = live.LiveStick(jog.Mapping()), Pad()
    def read(rb,y):
        pad.axes[4] = y
        pad.buttons[311] = rb
        return stick.poll(pad)
    assert read(True,-1.) == read(True,0.) == read(True,-1.) == 0.
    assert read(False,0.) == read(True,0.) == read(True,-.15) == 0.
    assert read(True,-.575) == pytest.approx(5.)
    assert read(True,-1.) == 10.
    assert read(True,1.) == read(True,1.) == 0.
    assert read(True,0.) == 0. and read(True,1.) == -10.
    assert read(False,1.) == read(True,1.) == 0.
    assert read(False,0.) == read(True,0.) == 0.
    assert read(True,-1.) == 10.
    pad.button_events = [(311,False,False),(311,True,False)]
    assert read(True,-1.) == 0.
    pad.button_events.clear()
    assert read(True,-1.) == 0.
    pad.connected = False
    with pytest.raises(RuntimeError,match='断开'):
        read(True,-1.)


def test_segment_mode_and_anchor():
    step = PositionSegment()
    continuous = PositionSegment(live=True)
    data = [.01,0,0,0,0,0]
    assert not step.accept(LIVE_LABEL+'1:2',data,2)
    assert not continuous.accept(CM_LABEL+'1:2',data,2)
    assert continuous.accept(LIVE_LABEL+'1:2',data,2)
    continuous.set_live_anchor(np.eye(4))
    xyz = [0.,0.,50.99]
    continuous.delta(xyz,xyz,1,.15,3)
    with pytest.raises(RuntimeError,match='范围'):
        continuous.allowed(xyz,xyz,[0.,0.,51.01],4)
    with pytest.raises(RuntimeError,match='范围'):
        continuous.delta([0.,0.,-50.99],[0.,0.,-51.],2,.15,5)
    with pytest.raises(RuntimeError,match='水平直线'):
        continuous.allowed([.59,0.,0.],[.59,0.,0.],[.61,0.,0.],6)


def test_live_profile_and_fixed_center():
    arm = SimpleNamespace(position_live=True, data=dict(schema='omi-sdk04-feedback-v1',
        position_live=True, envelope_radius_mm=52., envelope_anchor_mm=[0.,0.,0.]))
    poses = np.stack([np.eye(4), np.eye(4)])
    poses[:,2,3] = -19.
    jog.validate(arm, poses)
    assert live.room(poses[:,:3,3],np.zeros(3),np.array([0.,0.,1.])) == 69.
    poses[1,2,3] = poses[0,2,3] = -51.
    with pytest.raises(RuntimeError,match='范围'):
        jog.validate(arm, poses)
    for is_live, radius in [(True,21.), (False,52.)]:
        arm.position_live = is_live
        arm.data['envelope_radius_mm'] = radius
        with pytest.raises(RuntimeError,match='包络'):
            jog.validate(arm, poses)


def test_live_only_receiver_limits():
    with patch('cooking.real.receiver_preflight.inspect_receiver') as inspect:
        for is_live, radius in [(True,52.), (False,21.)]:
            jog.check_receiver(None, '/test', position=True, cm=True, live=is_live)
            assert inspect.call_args.kwargs['expected_limits'] == (radius,.06)


def simulate(pose, schedule, *, delay=11):
    # Drive the real sender and segment checks with 5 ms reference updates.
    clock = SimpleNamespace(ns=1000000000)
    clock.monotonic = lambda: clock.ns/1e9
    clock.monotonic_ns = clock.time_ns = lambda: clock.ns
    arm = jog.RightArm.__new__(jog.RightArm)
    arm.position_live = arm.position_jog = True
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    arm.data = dict(schema='omi-sdk04-feedback-v1',arm='B',position_jog=True,position_live=True,
                    envelope_radius_mm=52.,envelope_anchor_mm=pose[:3,3].tolist(),
                    jacobian=np.eye(6,7),jacobian_rows='v_m_per_rad,w_rad_per_rad',
                    wrist_jog_start=True)
    receiver = PositionSegment(live=True)
    receiver.set_live_anchor(pose)
    refs = [pose[:3,3].copy()]
    axis = jog.forward(pose)
    pad,stick = Pad(),live.LiveStick(jog.Mapping())
    rows,wire,segments = [], [], []
    run = SimpleNamespace(i=0,speed=0.)
    def actual():
        return refs[max(0,len(refs)-delay)]
    def sample():
        ref, q = refs[-1],actual()
        rb, y = schedule[run.i]
        pad.buttons[311],pad.axes[4] = rb, y
        def joints(x):
            return np.r_[np.rad2deg((x-receiver.anchor)/1000.),np.zeros(4)]
        out = np.stack([pose,pose])
        out[:,:3,3] = [q,ref]
        arm.data.update(host_ns=clock.ns,rt_frame=len(refs),q_deg=joints(q),
                        controller_cmd_deg=joints(ref),reference_joint_deg=joints(ref),
                        tcp_pose=out[0].tolist(),reference_tcp_pose=out[1].tolist())
        return out
    def publish(msg):
        label = msg.layout.dim[0].label
        assert receiver.accept(label,msg.data,clock.ns)
        run.speed = np.linalg.norm(msg.data)*10.
        wire.append((run.i,run.speed))
    def advance(dt):
        for _ in range(4):
            ref, q = refs[-1],actual()
            target = ref
            if run.speed:
                diff = receiver.delta(ref,q,len(refs),run.speed,clock.ns)
                if diff is not None and receiver.allowed(ref,q,ref+diff,clock.ns):
                    target = ref+diff
                    receiver.travel += np.linalg.norm(diff)
            refs.append(target)
            clock.ns += 5_000_000
        rows.append([run.speed,(refs[-1]-receiver.anchor)@axis,(actual()-receiver.anchor)@axis])
        run.i += 1
    arm.pub = SimpleNamespace(publish=publish)
    arm.sample = sample
    with patch.object(jog,'time',clock),patch.object(live,'time',clock):
        with pytest.raises(RuntimeError, match='ROS 已关闭'):
            live.run_live(arm,pad,stick,lambda: run.i<len(schedule),np.stack([pose,pose]),axis,
                          jog.validate,lambda trace:segments.append(list(trace)),
                          clock=clock.monotonic,sleep=advance)
    return np.array(rows),segments


def test_live_repeated_segments():
    schedule = [(False,0.),(True,0.)]+[(True,-1.)]*60+[(True,0.)]*15+[(True,1.)]*48
    schedule += [(False,1.)]*4+[(True,1.)]*20+[(False,0.),(True,0.)]+[(True,-.575)]*50+[(True,0.)]*20
    result,segments = simulate(np.array(right_standard()['tcp_pose']),schedule)
    assert len(segments)==3
    assert result[61,2]>8 and result[61,0]==pytest.approx(10.)
    assert not result[62:77,0].any() and not result[125:151,0].any()
    assert result[125,2] < result[76,2]-4.
    assert max(result[151:,0]) == pytest.approx(5.)
    assert np.max(abs(result[:,1]-result[:,2])) < .631


def test_live_held_at_boundary_can_return():
    schedule = [(False,0.),(True,0.)]+[(True,-1.)]*350+[(True,0.)]*15+[(True,1.)]*620+[(True,0.)]*15
    result,segments = simulate(np.array(right_standard()['tcp_pose']),schedule)
    assert len(segments)==2
    for series in result[:,1:].T:
        assert 49.9 < max(series) <= 50.
        assert -50. <= min(series) < -49.9
    assert not result[300:350,0].any() and not result[930:,0].any()
    assert np.max(abs(result[:,1]-result[:,2])) <= .63
