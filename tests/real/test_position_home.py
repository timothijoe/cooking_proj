"""Exercise the real Y sender and receiver in process with synthetic arm and pad."""
from types import SimpleNamespace
from unittest.mock import Mock
import threading

import numpy as np
import pytest

from cooking.real import position_home as h
from ros2.arm_delta_cmd.arm_delta_cmd.position_home import (
    HOME_Q, HOME_RADIUS, HOME_XYZ, HOLD, STOP, PREFIX, PositionHome, duration_ticks)
from .offline_receiver import receiver as rx


def test_fixed_endpoint_and_wire():
    assert np.array_equal(h.home.JOINTS,HOME_Q)
    assert np.allclose(h.home.HOME[:3,3],HOME_XYZ)
    p = PositionHome()
    assert not p.accept('xbox:position3:10:1:2',HOLD,2)
    assert not p.accept(PREFIX+'1:2',(.02,0,0,0,0,0),2)
    assert not p.accept(PREFIX+'1:2',HOLD,30000002)
    assert p.accept(PREFIX+'1:2',HOLD,2)
    assert not p.accept(PREFIX+'1:2',HOLD,3)
    assert p.accept(PREFIX+'1:4',STOP,4)
    assert not p.accept(PREFIX+'1:5',HOLD,5)
    assert not p.accept(PREFIX+'6:6',HOLD,6)
    for offset in ([0,9,0],[0,0,76]):
        with pytest.raises(RuntimeError):
            duration_ticks(HOME_Q,np.array(HOME_XYZ)+offset)
    with pytest.raises(RuntimeError):
        duration_ticks(np.array(HOME_Q)+13,HOME_XYZ)
    assert not h.arrived(h.home.HOME,np.array(HOME_Q)+.1)


def test_wait_for_new_y_press():
    rb,y = h.hand.RB,h.Y
    pad = SimpleNamespace(button_map=[rb,y,307],axes={},buttons={rb:True},
                          button_events=[],poll=lambda: True)
    assert not h.return_requested(pad,False)
    pad.buttons[y] = True
    pad.button_events = [(y,True,True)]
    assert not h.return_requested(pad,False)
    pad.button_events = [(rb,False,False),(y,True,False),(rb,True,False)]
    with pytest.raises(h.fingers.ReleasedRB):
        h.return_requested(pad,False)


@pytest.mark.parametrize('fault',['tap','instant','held','second_y','rb','rb_repress','x','disconnect',
                                  'hand','enabled','timeout','rejected'])
def test_rb_y(monkeypatch,fault):
    clock = SimpleNamespace(ns=1000000000)
    clock.monotonic_ns = clock.time_ns = lambda: clock.ns
    clock.monotonic = lambda: clock.ns/1e9
    for module in (rx,h,h.fingers):
        monkeypatch.setattr(module,'time',clock)
    arm = h.HomeArm.__new__(h.HomeArm)
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    node = rx.DeltaCtrlNode.__new__(rx.DeltaCtrlNode)
    node.position_jog = node.xbox_frames = node.position_home = True
    node.segment = rx.PositionHome()
    node.envelope_radius_mm = HOME_RADIUS
    node.manual_frame, node.manual_command_rate, node.manual_smoothing_s = rx.FRAME_BASE, 10., 0.
    node.arm, node.arm_idx, node.start_mode = 'B', 1, 1
    node.queue_source, node.have_goal = 'manual', False
    node.lock, node.dcss = threading.Lock(), None
    node.qualification_static_test, node.feedback_fault = False, None
    node.feedback_fault_generation,node.get_clock = 0,Mock()
    node.ctrl_rate, node.manual_timeout = 200., .06
    node.max_step_deg, node._check_tactile_guard = 2., lambda: None
    node.get_logger, node.hil_finish = Mock(), Mock()
    node.robot, node.tk, node.kine = Mock(), Mock(), Mock()
    start = np.array(HOME_Q)+[0,1.,0,0,0,0,0]
    node.cur_joints = start.tolist()
    node.pending_guard_hold = False
    refs = [start]
    def fk(q):
        a = h.home.HOME.copy()
        a[2,3] += (q[1]-HOME_Q[1])*8.
        return a.tolist()
    node.kine.fk.side_effect = fk
    node.position_start = rx.PositionStart(fk)
    node.tcp_anchor = np.array(fk(start))[:3,3].tolist()
    arm.data = dict(position_home=True,home_q_deg=HOME_Q,envelope_radius_mm=HOME_RADIUS,
                    envelope_anchor_mm=node.tcp_anchor,reference_joint_deg=start.tolist())
    messages = []
    def publish(msg):
        clock.ns += 1
        messages.append(tuple(msg.data))
        if fault=='timeout' and len(refs)>80 and tuple(msg.data)==HOLD:
            return
        result = node._delta_callback(msg,manual=True)
        if fault!='rejected':
            assert result['accepted']
    arm.pub = SimpleNamespace(publish=publish)
    def sample(timeout=.04):
        for _ in range(2):
            clock.ns += 5000000
            q = refs[max(0,len(refs)-8)].tolist()
            node.robot.load_feedback.return_value = dict(
                q_deg=q,servo_cmd_deg=q,controller_cmd_deg=refs[-1].tolist(),
                rt_frame=len(refs),controller_state=dict(cur=1,cmd=1,err=0))
            node.robot.set_joint_cmd_pose.return_value = not (fault=='rejected' and len(refs)==80)
            node.ctrl_loop()
            refs.append(np.array(node.cur_joints))
            if node.feedback_fault:
                raise RuntimeError(node.feedback_fault['reason'])
        arm.data.update(host_ns=clock.ns,q_deg=q,home_tick=node.segment.tick,
                        home_done=node.segment.done,home_closed=node.segment.closed,home_tag=node.segment.tag)
        return np.array([fk(q),fk(node.cur_joints)])
    arm.sample = sample
    monkeypatch.setattr(h.pair,'start_sample',lambda *a,**kw: None)
    monkeypatch.setattr(h.fingers,'wait_rb',lambda *a: None)
    def status(diag,timeout):
        if fault=='enabled' and len(refs)>80:
            raise RuntimeError('手指使能')
    monkeypatch.setattr(h.hand,'status',status)
    monkeypatch.setattr(h.hand,'position',lambda s: np.full(20,.02 if fault=='hand' and len(refs)>80 else 0.))
    rb,y = h.hand.RB,h.Y
    pad = SimpleNamespace(button_map=[rb,y,307],axes={0:1.,4:-1.},cplus_repeat_buttons_only=True)
    def poll():
        # Same 16 samples as the interrupted 12:59 trial, then Y released.
        release_at = 0 if fault=='instant' else 16
        pad.buttons = {rb:True,y:fault=='held' or len(messages)<release_at}
        pad.button_events = [(y,True,False)] if not messages else []
        if len(messages)==release_at and fault!='held':
            pad.button_events.append((y,False,False))
        if len(refs)>80:
            if fault=='disconnect':
                return False
            if fault in ('rb','rb_repress'):
                pad.buttons[rb] = fault=='rb_repress'
                pad.button_events = [(rb,False,False)]
                if fault=='rb_repress':
                    pad.button_events.append((rb,True,False))
            if fault=='x':
                pad.button_events = [(307,True,False),(307,False,False)]
            if fault=='second_y' and len(messages)==45:
                pad.button_events = [(y,True,False),(y,False,False)]
        return True
    pad.poll = poll
    task = h.Return(arm,np.zeros(20))
    if fault in ('tap','instant','held','second_y'):
        task.execute(pad,None,None)
        assert node.segment.done and np.allclose(node.cur_joints,HOME_Q)
        assert node.robot.set_joint_cmd_pose.call_count==node.segment.ticks
    else:
        with pytest.raises(RuntimeError):
            task.execute(pad,None,None)
        assert not node.segment.done and node.segment.tick<95
    assert messages[-1]==STOP and set(messages[:-1])=={HOLD}
    assert not node.have_goal and not node.tk.solve_tcp_delta_ik.called
    count = node.robot.set_joint_cmd_pose.call_count
    node.ctrl_loop()
    assert node.robot.set_joint_cmd_pose.call_count==count
