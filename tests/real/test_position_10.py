"""Offline 50 Hz sender + 200 Hz receiver with a delayed kinematic wrist."""
import threading
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from cooking.real import omi_wrist_jog as jog
from cooking.real.poses import right_standard
from .offline_receiver import receiver


def simulate(pose, *, delay=11, sign=-1, dropout=False, stall=False, release=False):
    # In the linear test plant, one degree is 10 mm. No SDK, device or ROS transport.
    clock = SimpleNamespace(ns=1000000000)
    clock.monotonic = lambda: clock.ns / 1e9
    clock.monotonic_ns = clock.time_ns = lambda: clock.ns
    arm = jog.RightArm.__new__(jog.RightArm)
    arm.position_10 = arm.position_jog = True
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    arm.data = dict(arm='B', position_jog=True, position_10=True,
                    envelope_anchor_mm=pose[:3,3].tolist())
    node = receiver.DeltaCtrlNode.__new__(receiver.DeltaCtrlNode)
    node.position_jog = node.xbox_frames = True
    node.envelope_radius_mm = 21.
    node.segment = receiver.PositionSegment()
    node.manual_frame, node.manual_command_rate, node.manual_smoothing_s = receiver.FRAME_BASE, 10., 0.
    node.arm, node.arm_idx, node.start_mode = 'B', 1, 1
    node.queue_source, node.have_goal = 'manual', False
    node.lock, node.dcss, node.tcp_anchor = threading.Lock(), None, pose[:3,3].tolist()
    node.qualification_static_test, node.feedback_fault = False, None
    node.ctrl_rate, node.manual_timeout = 200., .06
    node.max_step_deg, node._check_tactile_guard = 2., lambda: None
    node.get_logger, node.hil_finish = Mock(), Mock()
    node.robot, node.tk, node.kine = Mock(), Mock(), Mock()
    node.cur_joints = [0.]*7
    node.pending_guard_hold = False
    refs = [np.zeros(7)]
    samples = []
    def fk(q):
        m = pose.copy()
        m[:3,3] += np.array(q[:3])*10.
        return m.tolist()
    node.kine.fk.side_effect = fk
    node.tk.solve_tcp_delta_ik.side_effect = lambda q,d,*_: (True, (np.array(q)+np.array(d+[0.]*4)/10.).tolist(), None)
    node.position_start = receiver.PositionStart(fk)
    def publish(msg):
        assert node._delta_callback(msg,manual=True)['accepted']
    arm.pub = SimpleNamespace(publish=publish)
    with patch.object(receiver, 'time', clock), patch.object(jog, 'time', clock):
        task = jog.Step(arm, np.stack([pose,pose]), sign, clock.monotonic())
        arm.publish(0.)
        for i in range(1, 801):
            clock.ns += 5000000
            q = refs[0 if stall else max(0, len(refs)-max(1,delay))]
            current = np.array(fk(q))
            reference = np.array(fk(refs[-1]))
            arm.data['host_ns'] = clock.ns
            node.robot.load_feedback.return_value = dict(
                q_deg=q.tolist(), servo_cmd_deg=q.tolist(), controller_cmd_deg=refs[-1].tolist(),
                rt_frame=i, controller_state=dict(cur=1,cmd=1,err=0))
            if release and i == 81:
                arm.publish(0.)
            if i%4 == 0 and not ((dropout or release) and i>80):
                lag = reference[:3,3]-current[:3,3]
                v = task.tick(np.stack([current,reference]),lag,np.linalg.norm(lag),
                              clock.monotonic(), echo_ok=True)
                arm.publish(v)
                task.receiver.speed = v
                if task.done:
                    break
            node.ctrl_loop()
            refs.append(np.array(node.cur_joints))
            samples.append([i*.005, np.linalg.norm(refs[-1]-refs[-2])*2000.,
                            np.linalg.norm(refs[-1]-q)*10., np.linalg.norm(refs[-1])*10.])
            if (dropout or release) and i>=110:
                break
    return task, np.array(samples)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('delay', [0, 11, 12, 24])
def test_position_10_trajectory(sign, delay):
    task, samples = simulate(np.array(right_standard()['tcp_pose']),delay=delay,sign=sign)
    assert task.done and task.actual == pytest.approx(3., abs=.026)
    assert samples[:,1].max() <= 10.000001 and samples[:,2].max() <= .630001
    if delay in (11,12):
        assert samples[:,1].max() == pytest.approx(10.)
    assert samples[:,3].max() <= 3.000001


def test_position_10_dropout():
    task, samples = simulate(np.array(right_standard()['tcp_pose']),dropout=True)
    assert not task.done
    assert samples[-1,3]-samples[79,3] <= .600001
    assert not samples[91:,1].any()


def test_position_10_stall():
    with pytest.raises(RuntimeError,match='停滞'):
        simulate(np.array(right_standard()['tcp_pose']),stall=True)


def test_segment_heartbeat():
    s = receiver.PositionSegment()
    def heartbeat(tag, stamp, speed, age=0):
        return s.accept(f'{jog.CM_LABEL}{tag}:{stamp}', [speed/10,0,0,0,0,0], stamp+age)
    assert not heartbeat(1,2,10)
    assert heartbeat(1,3,.15)
    assert not heartbeat(1,3,.15)
    assert not heartbeat(1,4,-.2)
    assert not heartbeat(1,5,.2,30_000_000)
    assert heartbeat(1,6,0)
    assert not heartbeat(1,7,.15)
    assert heartbeat(8,9,.15)
    assert not heartbeat(8,60_000_009,.2)


def test_position_10_release():
    task, samples = simulate(np.array(right_standard()['tcp_pose']),release=True)
    assert not task.done and samples[79,1] > 9.
    assert not samples[80:,1].any()


def test_position_10_mode_and_echo():
    arm = jog.RightArm.__new__(jog.RightArm)
    arm.position_jog = arm.position_10 = True
    with pytest.raises(RuntimeError, match='快慢档'):
        arm.update(SimpleNamespace(data='{"arm":"B","position_fast":false}'))
    follow = jog.Position10Follow()
    for i in range(30):
        follow.observe(.02*i, .2, .3, .1, False)
        assert follow.command(.02*i, 3., .3, .2, .1) <= 1.


def test_position_10_cap_and_stale_frame():
    seg = receiver.PositionSegment()
    assert seg.accept(jog.CM_LABEL+'1:2', [.01,0,0,0,0,0], 2)
    xyz = [0.,0.,0.]
    assert seg.delta(xyz,xyz,1,10.,3) == [.05,0.,0.]
    with pytest.raises(RuntimeError, match='未更新'):
        seg.delta(xyz,xyz,1,10.,4)
    assert not seg.allowed([.61,0.,0.],xyz,[.66,0.,0.],5)
    seg.travel = 2.99
    end = [2.99,0.,0.]
    assert seg.delta(end,end,2,10.,6)[0] == pytest.approx(.01)
    with pytest.raises(RuntimeError, match='过期'):
        seg.delta(end,end,3,10.,60_000_002)
