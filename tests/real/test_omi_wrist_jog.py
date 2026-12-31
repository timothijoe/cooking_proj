"""Offline tests of the local B-arm sender with fake input and feedback."""
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real import omi_wrist_jog as jog, wuji_pair as pair
from cooking.real.gamepad_control import Mapping
from cooking.real.poses import right_standard

POSE = np.array(right_standard()['tcp_pose'])


def _startup_sample(joint, offset, frame=1):
    target = [0.] * 7
    target[joint-1] = offset
    data = dict(controller_state=dict(cur=2, cmd=2, err=0), rt_frame=frame,
                controller_cmd_deg=target, reference_joint_deg=target, q_deg=[0.]*7,
                jacobian=np.eye(6, 7), jacobian_rows='v_m_per_rad,w_rad_per_rad',
                wrist_jog_start=True)
    poses = np.stack([POSE, POSE])
    poses[1, :3, 3] += pair.controller_offset(data)
    return data, poses


def _receiver_start(monkeypatch, joint, offset, *, jog_enabled=True, transient=0.):
    from .offline_receiver import receiver
    monkeypatch.setattr(receiver, 'time', SimpleNamespace(sleep=lambda _: None, monotonic=lambda: 0.))
    frames = iter(_startup_sample(joint, offset + (transient if i == 33 else 0.), i)[0]
                  for i in range(100))
    robot = SimpleNamespace(load_feedback=lambda _: next(frames))
    return receiver.pair_start_reference(robot, 1, wrist_jog=jog_enabled)


@pytest.mark.parametrize('value', [.24354, .4999, -.4999])
def test_jog_only_wider_j1_start(monkeypatch, value):
    data, poses = _startup_sample(1, value)
    assert _receiver_start(monkeypatch, 1, value)[0] == data['controller_cmd_deg']
    pair.start_sample(poses, data, wrist_jog=True)
    with pytest.raises(RuntimeError, match='J1 .*0.15°'):
        _receiver_start(monkeypatch, 1, value, jog_enabled=False)
    with pytest.raises(pair.JointOffsetError, match='J1 .*0.15°'):
        pair.start_sample(poses, data)
    del data['wrist_jog_start']
    with pytest.raises(pair.JointOffsetError, match='J1 .*0.15°'):
        pair.start_sample(poses, data, wrist_jog=True)


@pytest.mark.parametrize('joint,value', [(1,.5), (1,-.5), (2,.2), (3,.15), (7,-.15)])
def test_jog_start_rejects_at_boundary(monkeypatch, joint, value):
    data, poses = _startup_sample(joint, value)
    with pytest.raises(RuntimeError, match=f'J{joint} 偏差'):
        _receiver_start(monkeypatch, joint, value)
    with pytest.raises(pair.JointOffsetError, match=f'J{joint} 偏差'):
        pair.start_sample(poses, data, wrist_jog=True)


def test_jog_start_rejects_unstable_or_transient_j1(monkeypatch):
    with pytest.raises(RuntimeError, match='J1 目标、实测或偏差变化'):
        _receiver_start(monkeypatch, 1, .24, transient=.02)
    with pytest.raises(RuntimeError, match='J1 偏差'):
        _receiver_start(monkeypatch, 1, .24, transient=.27)


class Pad:
    def __init__(self):
        self.axes = {4: 0.}
        self.buttons = {}
        self.button_events = []
        self.error = ''
        self.connected = True

    def poll(self):
        return self.connected


def test_axis_and_tilt():
    np.testing.assert_allclose(jog.forward(POSE)*3., [.902, 0., -2.861], atol=.001)
    tilted = np.eye(4)
    tilted[:3, :3] = [[1, 0, 0], [0, .8, -.6], [0, .6, .8]]
    np.testing.assert_allclose(jog.forward(tilted), [0, 0, 1])
    tilted[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    with pytest.raises(RuntimeError, match='竖直'):
        jog.forward(tilted)


def test_must_release_then_arm_from_center(stick):
    pad = Pad()
    pad.buttons[311] = True
    assert not stick.poll(pad)
    pad.axes[4] = -1.
    assert not stick.poll(pad)
    pad.axes[4] = 0.
    pad.buttons.clear()
    assert not stick.poll(pad)
    pad.buttons[311] = True
    assert not stick.poll(pad)
    for y, expected in [(-.64, 0), (-.65, 1), (-1., 0), (1., 0), (.14, 0), (.65, -1)]:
        pad.axes[4] = y
        assert stick.poll(pad) == expected
    pad.axes[3] = 1.
    with pytest.raises(RuntimeError):
        stick.poll(pad)


@pytest.fixture
def stick():
    return jog.Stick(Mapping())


def replay(mode, commands, trace, stick, *, position=False, fast=False, delay=0):
    now, pad = [0.], Pad()
    poses = np.stack([POSE, POSE])
    anchor = POSE[:3, 3].copy()
    if mode == 'limit':
        anchor -= jog.forward(POSE)*18.
    data = dict(schema='omi-sdk04-feedback-v1', valid=True, arm='B', control_armed=True,
                calib_mode='identity', frame='sdk_base', pose_unit='mm',
                controller_state=dict(cur=2, cmd=2, err=0),
                controller_tool=dict(tool_kine=[0.]*6, tool_dyna=pair.TOOL),
                tcp_pose=poses[0], reference_tcp_pose=poses[1], envelope_radius_mm=21.,
                envelope_anchor_mm=anchor, jacobian_rows='v_m_per_rad,w_rad_per_rad',
                jacobian=np.eye(6, 7), controller_cmd_deg=np.zeros(7),
                reference_joint_deg=np.zeros(7), q_deg=np.zeros(7))

    if position:
        data.update(position_jog=True, position_fast=fast, wrist_jog_start=True, controller_state=dict(cur=1,cmd=1,err=0))
        data['controller_tool'].update(vel_ratio=10., acc_ratio=10.)

    def publish(msg):
        expected = jog.POSITION_FAST_LABEL if fast else jog.POSITION_LABEL
        assert msg.layout.dim[0].label == (expected if position else 'xbox:base')
        d = np.array(msg.data)
        assert np.linalg.norm(d) <= (.1600001 if fast else .1000001) and not d[[1, 3, 4, 5]].any()
        commands.append(d)

    def advance(dt):
        now[0] += dt
        if commands and mode != 'no_reference':
            # Receiver holds last velocity. Manual rate 10 Hz, independent of sender refresh.
            movement = commands[-1][:3]*10.*dt
            poses[1, :3, 3] += movement
            if mode != 'stall' and not (mode == 'partial' and now[0] > .8):
                if len(commands) > delay:
                    poses[0, :3, 3] += commands[-1-delay][:3]*10.*dt

    def sample(timeout=.08):
        t = now[0]
        data['host_ns'] = jog.time.time_ns()
        data['rt_frame'] = data.get('rt_frame', 0)+1
        data['servo_cmd_deg'] = data['q_deg']
        data['tcp_pose'], data['reference_tcp_pose'] = poses.tolist()
        pad.buttons[311] = t >= .04
        pad.axes[4] = (1. if mode == 'back' else -1.) if t >= .12 else 0.
        if t >= .6:
            if mode == 'release':
                pad.buttons.clear()
            elif mode == 'tap':
                pad.button_events = [(311, False, False), (311, True, False)]
            elif mode == 'drop':
                pad.connected = False
            elif mode == 'reverse':
                pad.axes[4] = 1.
            elif mode == 'feedback':
                raise RuntimeError('反馈超时')
            elif mode == 'cycle':
                pad.axes[4] = 0. if t < 6. else 1.
        if t > 12.:
            raise RuntimeError('end')
        return poses.copy()

    arm = jog.RightArm.__new__(jog.RightArm)
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    arm.position_jog = position
    arm.position_fast = fast
    arm.data, arm.sample, arm.pub = data, sample, SimpleNamespace(publish=publish)
    jog.start_feedback(arm, '确认后复核', zt=True)
    jog.run(arm, pad, stick, lambda: True, trace,
            clock=lambda: now[0], sleep=advance)


@pytest.mark.parametrize('mode,count', [('hold', 1), ('cycle', 2)])
def test_single_steps(mode, count, stick):
    commands, trace = [], []
    with pytest.raises(RuntimeError, match='^end$'):
        replay(mode, commands, trace, stick)
    steps = [r for r in trace if r['done']]
    assert len(steps) == count
    for i, row in enumerate(steps):
        assert row['actual_mm'] == pytest.approx(3., abs=.03)
        np.testing.assert_allclose(row['axis'], jog.forward(POSE)*(-1)**i)
    assert not commands[-1].any()


@pytest.mark.parametrize('mode,message', [('stall', '停滞'), ('no_reference', '参考停滞'),
                                          ('tap', '松开'), ('release', '松开'),
                                          ('drop', '断开'), ('reverse', '反向'), ('feedback', '超时')])
def test_abort_stops_without_retry(mode, message, stick):
    commands, trace = [], []
    with pytest.raises(RuntimeError, match=message):
        replay(mode, commands, trace, stick)
    assert np.any(commands) and not commands[-1].any()
    assert not any(row['done'] for row in trace)
    if mode == 'stall':
        assert trace[0]['stage'] == 'trigger'
        assert trace[-1]['stage'] == 'aborted' and '停滞' in trace[-1]['reason']
        assert trace[-1]['reference_mm'] > .5 and trace[-1]['speed_mm_s'] == 0.
        assert jog.response(trace)['max_ref_echo_deg'] == 0.
        assert trace[0]['reference_tcp_pose'] != trace[-1]['reference_tcp_pose']
        assert max(row['reference_mm'] for row in trace) <= .631


def test_refuse_out_of_workspace(stick):
    commands = []
    with pytest.raises(RuntimeError, match='包络'):
        replay('limit', commands, [], stick)
    assert not commands


def _line_sample(sign=1):
    poses = np.stack([POSE, POSE])
    arm = SimpleNamespace(data={'envelope_anchor_mm': POSE[:3, 3].tolist()})
    task = jog.Step(arm, poses, sign, 0.)
    poses[:, :3, 3] += np.outer([2.29627, 2.45629], task.axis)
    poses[0, :3, 3] -= .58468*task.side
    poses[0, 1, 3] -= .14211
    poses[1, :3, 3] -= .02557*task.side
    poses[1, 1, 3] -= .03575
    return arm, task, poses


@pytest.mark.parametrize('sign', [-1, 1])
def test_measured_line_deviation_warns_once_and_records(sign, capsys):
    arm, task, poses = _line_sample(sign)
    for t in (.02, .04):
        assert task.tick(poses, .16*task.axis, .62487, t, echo_ok=True) > 0.
    assert capsys.readouterr().out.count('仅提示') == 1
    row = jog.capture(task, arm, poses, .62487, 'tracking')
    assert row['lateral_mm'] == pytest.approx(-.58468)
    assert row['height_delta_mm'] == pytest.approx(-.14211)
    assert row['line_deviation_mm'] == pytest.approx(.6017, abs=.0001)
    assert row['reference_line_deviation_mm'] == pytest.approx(.044, abs=.0001)
    assert not row['done']


@pytest.mark.parametrize('which', [0,1])
@pytest.mark.parametrize('dy', [-.61,.61])
def test_height_still_stops(which, dy):
    _, task, poses = _line_sample()
    poses[which,1,3] = task.origin[which,1,3]+dy
    with pytest.raises(RuntimeError, match='高度变化'):
        task.tick(poses, np.zeros(3), .61, .02, echo_ok=True)


def test_unexpected_reference_still_stops():
    _, task, poses = _line_sample()
    poses[1,:3,3] -= .60*task.side
    with pytest.raises(RuntimeError, match='接收端参考轨迹异常'):
        task.tick(poses, np.zeros(3), .1, .02, echo_ok=True)


def test_lateral_error_cannot_fake_arrival():
    _, task, poses = _line_sample()
    poses[:,:3,3] = task.origin[:,:3,3]+jog.STEP*task.axis
    poses[0,:3,3] += .61*task.side
    for t in (.02,.62,1.42):
        assert task.tick(poses, np.zeros(3), .1, t, echo_ok=True) == 0.
        assert not task.done
    with pytest.raises(RuntimeError, match='三维位置差 0.610'):
        task.tick(poses, np.zeros(3), .1, 2.04, echo_ok=True)


@pytest.mark.parametrize('channel,mm', [('腕部实测', .070), ('腕部实测', .102),
                                       ('接收端参考', .102), ('关节折算偏差', .102)])
def test_omi_start_report_does_not_change_decision(channel, mm, capsys, tmp_path):

    class StaticArm:
        count = 0

        def sample(self, timeout):
            self.count += 1
            # A single transient at frame 42. Keep FK and joint bias consistent.
            a, b = {'腕部实测': (1., .5), '接收端参考': (.5, 1.),
                    '关节折算偏差': (-.5, .5)}[channel]
            shift = mm if self.count == 42 else 0.
            poses = np.stack([POSE, POSE])
            poses[:, 0, 3] += np.array([a, b])*shift
            cmd = np.zeros(7)
            cmd[0] = np.degrees((b-a)*shift/1000.)
            self.data = dict(host_ns=self.count, rt_frame=self.count,
                             jacobian=np.eye(6, 7), jacobian_rows='v_m_per_rad,w_rad_per_rad',
                             controller_cmd_deg=cmd, reference_joint_deg=cmd, q_deg=np.zeros(7))
            self.start_samples.append((poses, self.data))
            return poses

    arm = StaticArm()
    if mm > .1:
        with pytest.raises(SystemExit, match='变化 0.102 mm'):
            jog.preflight(arm, '运行前预检', tmp_path.joinpath)
    else:
        jog.preflight(arm, '运行前预检', tmp_path.joinpath)
    assert arm.count == 100 and arm.start_samples is None
    report = json.loads((tmp_path/'omi_jog_start_1.json').read_text())
    assert len(report['samples']) == 100 and report['samples'][41]['rt_frame'] == 42
    assert f'{channel} {mm:.5f} mm（第 42 帧），末帧变化 0.00000 mm' in capsys.readouterr().out


def test_no_receiver_explains_two_terminals(monkeypatch):
    client = SimpleNamespace(wait_for_service=lambda timeout_sec: False)
    cleaned = []
    node = SimpleNamespace(create_client=lambda *_: client, destroy_client=cleaned.append)
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(ok=lambda: True))
    monkeypatch.setitem(sys.modules, 'rcl_interfaces.srv', SimpleNamespace(GetParameters=object))
    with pytest.raises(RuntimeError, match='未发现 /delta_ctrl_node') as exc:
        jog.check_receiver(node, pair.TOPIC)
    assert '终端 1' in str(exc.value) and '终端 2' in str(exc.value)
    assert cleaned == [client]


def test_wrong_arm_feedback_rejected():
    arm = jog.RightArm.__new__(jog.RightArm)
    with pytest.raises(RuntimeError, match='非右臂'):
        arm.update(SimpleNamespace(data=json.dumps(dict(arm='A'))))


def test_reference_progress_when_sender_throttles():
    # Last second of zt_omi_wrist_jog_1798683701057329176.
    watch = jog.ReferenceProgress(0.)
    watch.check(2.73, .897170)
    watch.speed = .012103
    watch.check(3.73, .910202)
    assert watch.requested == pytest.approx(.012103)
    watch.speed = 0.
    watch.check(4., .910202)
    assert watch.requested == pytest.approx(.012103)
    # If commands resume but the reference stays frozen, trip the watchdog.
    watch.speed = .25
    with pytest.raises(RuntimeError, match='参考停滞'):
        watch.check(4.08, .910202)


def test_horizontal_budget_needs_measured_progress_and_echo():
    follow = jog.HorizontalFollow()
    follow.observe(0., .001, .63, .63, True)
    assert follow.limit == .63 and follow.pause_mm == .65
    follow.observe(.5, .20, .83, .63, False)
    assert follow.limit == .63
    follow.observe(.52, .20, .83, .63, True)
    assert follow.limit == .75 and follow.pause_mm == .77
    follow.observe(2.01, .20, .91, .71, True)
    assert follow.limit == .63
    assert follow.command(2.01, 3., .91, .20, .71, .71) == 0.
    follow.observe(2.03, .20, .81, .61, False)
    assert follow.pause_mm == .65
    assert pair.JogFollow().pause_mm == .65


@pytest.mark.parametrize('axial,side', [(.63,0.), (.61,.22), (.72,.12), (.75,0.), (.76,0.)])
def test_horizontal_extra_speed_and_3d_headroom(axial, side):
    follow = jog.HorizontalFollow()
    added = np.hypot(axial, side)
    follow.observe(0., .25, .25+axial, added, True)
    for i in range(51):
        v = follow.command(i*.02, 3., .25+axial, .25, added, axial)
    if added >= .75:
        assert v == 0.
    else:
        assert 0. < v <= .25
        assert added+.24*v <= .750001
        assert np.hypot(axial+.32*v,side) <= .750001


def test_wrist_moves_then_stalls_in_extra_band(stick):
    commands, trace = [], []
    with pytest.raises(RuntimeError, match='腕部跟踪停滞'):
        replay('partial', commands, trace, stick)
    assert max(r['lead_limit_mm'] for r in trace) == .75
    assert .63 < max(r['reference_mm']-r['actual_mm'] for r in trace) <= .750001
    assert trace[-2]['lead_limit_mm'] == .63 and trace[-2]['speed_mm_s'] == 0.
    assert not commands[-1].any() and not any(r['done'] for r in trace)


@pytest.mark.parametrize('side,age,axis', [('A', 0, [1., 0, 0]), ('B', 90_000_000, [1., 0, 0]),
                                          ('B', 0, [0., 1, 0]), ('B', 0, [2., 0, 0])])
def test_output_guard_allows_only_stop(side, age, axis):
    sent = []
    arm = jog.RightArm.__new__(jog.RightArm)
    arm.pub = SimpleNamespace(publish=lambda msg: sent.append(msg.data))
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    arm.data = dict(arm=side, host_ns=jog.time.time_ns()-age)
    arm.jog_vector = np.array(axis)
    with pytest.raises(RuntimeError):
        arm.publish(.1)
    assert not sent
    arm.publish(0.)
    assert sent == [[0.]*6]


def test_local_entry_with_no_external_workspace(tmp_path):
    root = Path(__file__).resolve().parents[2]
    env = dict(os.environ, HOME=str(tmp_path), PYTHONPATH=str(tmp_path))
    env.pop('COOKING_OMI_HARDWARE', None)
    proc = subprocess.run(['bash', str(root/'tools/real/wrist_jog.sh'), 'zt', 'offline'],
                          cwd=tmp_path, env=env, check=True, capture_output=True, text=True)
    assert '本项目右臂 B' in proc.stdout and '0.902' in proc.stdout


def test_position_one_step_only(stick):
    commands, trace = [], []
    replay('cycle', commands, trace, stick, position=True)
    assert trace[-1]['done'] and trace[-1]['actual_mm'] == pytest.approx(3., abs=.03)
    assert sum(r['stage'] == 'trigger' for r in trace) == 1
    assert not commands[-1].any()


def test_position_rb_release(stick):
    commands, trace = [], []
    with pytest.raises(RuntimeError, match='松开'):
        replay('release', commands, trace, stick, position=True)
    assert np.any(commands) and not commands[-1].any()
    assert not any(r['done'] for r in trace)


def test_position_disallows_old_sender_or_receiver_and_residual():
    data, poses = _startup_sample(1, .02)
    data.update(valid=True, arm='B', control_armed=True, frame='sdk_base', pose_unit='mm',
                calib_mode='identity', tcp_pose=poses[0], reference_tcp_pose=poses[1],
                controller_tool=dict(tool_kine=[0.]*6, tool_dyna=pair.TOOL, vel_ratio=10., acc_ratio=5.))
    with pytest.raises(RuntimeError, match='模式不匹配'):
        pair.pose(data, position=True)
    data.update(position_jog=True)
    with pytest.raises(RuntimeError, match='臂状态'):
        pair.pose(data, position=True)
    data['controller_state'].update(cur=1, cmd=1)
    with pytest.raises(RuntimeError, match='模式不匹配'):
        pair.pose(data)
    with pytest.raises(RuntimeError, match='起步目标差'):
        pair.start_sample(pair.pose(data, position=True), data, wrist_jog=True)
    data['controller_tool']['acc_ratio'] = 11.
    with pytest.raises(RuntimeError, match='acc_ratio'):
        pair.pose(data, position=True)


def test_position_startup_reads_only_b(monkeypatch):
    from .offline_receiver import receiver
    from unittest.mock import Mock
    monkeypatch.setattr(receiver, 'time', SimpleNamespace(sleep=lambda _: None, monotonic=lambda: 0.))
    for flag in ('WUJI_PAIR_ONLY', 'WUJI_WRIST_JOG_ONLY', 'OMI_XBOX_REUSE_STATE'):
        monkeypatch.setenv(flag, '1')
    node = receiver.DeltaCtrlNode.__new__(receiver.DeltaCtrlNode)
    node.arm, node.arm_idx, node.start_mode = 'B', 1, 1
    node.xbox_frames = node.position_jog = True
    node.tool_dynamic_params, node.calib_mode = pair.TOOL, 'identity'
    node.arrival_probe_enabled, node.envelope_radius_mm = False, 21.
    node.tk, node.dcss, node.kine = Mock(), object(), Mock()
    node.cur_joints = [0.]*7
    node.tk.calibrate_tcp_tool.return_value = True, np.eye(4).tolist()
    node.kine.fk.return_value = POSE.tolist()
    node.get_logger = Mock()
    state = dict(cur=1, cmd=1, err=0)
    node.robot = robot = Mock()
    robot.native.current_state.return_value = 1
    robot.load_tool.return_value = dict(tool_dyna=pair.TOOL, tool_kine=[0.]*6, vel_ratio=10., acc_ratio=10.)
    robot.subscribe.return_value = dict(states=[None,dict(raw_state=state)],
                                        outputs=[None,dict(fb_joint_pos=[0.]*7)])
    robot.load_feedback.side_effect = [dict(rt_frame=i, controller_state=state, q_deg=[0.]*7,
                                            controller_cmd_deg=[.11186]+[0.]*6,
                                            servo_cmd_deg=[0.]*7) for i in range(1,101)]
    node._initialize_tcp_and_mode()
    assert node.cur_joints == [0.]*7
    assert robot.load_feedback.call_count == 100
    for name, args, kwargs in robot.mock_calls:
        if name == 'subscribe':
            assert args == (node.dcss,)
        else:
            assert name in ('load_tool','load_feedback','native.current_state') and args == (1,)
    state.update(cmd=2)
    with pytest.raises(RuntimeError, match='位置跟随'):
        node._verify_xbox_state()


@pytest.mark.parametrize('manual,label,values', [
    (False, jog.POSITION_LABEL, [.1,0,0,0,0,0]),
    (True, 'xbox:base', [.1,0,0,0,0,0]),
    (True, 'xbox:walk:1', [0,0,2.5,0,0,0]),
    (True, jog.POSITION_LABEL, [0,.01,0,0,0,0]),
    (True, jog.POSITION_LABEL, [0,0,0,0,.01,0]),
    (True, jog.POSITION_LABEL, [.1,0,.1,0,0,0]),
])
def test_position_receiver_wire_guard(manual, label, values):
    import threading
    from .offline_receiver import receiver
    node = receiver.DeltaCtrlNode.__new__(receiver.DeltaCtrlNode)
    node.position_jog = node.xbox_frames = True
    node.qualification_static_test = False
    node.manual_frame, node.manual_command_rate, node.manual_smoothing_s = receiver.FRAME_BASE, 10., 0.
    node.queue_source, node.have_goal = 'manual', False
    node.lock, node.robot, node.kine = threading.Lock(), object(), object()
    node.feedback_fault, node._check_tactile_guard = None, lambda: None
    msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace(label=jog.POSITION_LABEL)]),
                          data=[.06,0,-.08,0,0,0])
    assert node._delta_callback(msg, manual=True)['accepted'] and node.have_goal
    assert node.manual_velocity == [.6,0,-.8,0,0,0]
    msg.layout.dim[0].label, msg.data = label, values
    assert not node._delta_callback(msg, manual=manual)['accepted']
    assert not node.have_goal and not any(node.manual_velocity)


def test_position_sdk_final_mode_check():
    from unittest.mock import Mock
    from ros2.arm_delta_cmd.arm_delta_cmd.sdk04 import Robot04
    native = Mock()
    robot = Robot04(None, native=native)
    robot.required_mode = 1
    state = dict(cur=1, cmd=1, err=0)
    robot._feedback_snapshot = lambda: dict(arms=[{},dict(state=state)])
    native.current_state.return_value = 1
    native.runtime_set_joint_pos_cmd.return_value = 0
    assert robot.set_joint_cmd_pose('B', [1.]*7)
    with pytest.raises(RuntimeError):
        robot.set_joint_cmd_pose('A', [1.]*7)
    native.current_state.return_value = 2
    with pytest.raises(RuntimeError):
        robot.set_joint_cmd_pose('B', [1.]*7)
    state.update(cmd=2)
    with pytest.raises(RuntimeError):
        robot.require_motion_ready(1)
    native.runtime_set_joint_pos_cmd.assert_called_once_with(1, [1.]*7)


def test_position_old_input_is_not_a_tracking_error():
    from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import PositionStart
    data, poses = _startup_sample(1, .11186)
    poses[1] = poses[0]
    data.update(position_jog=True, position_bootstrap=True, servo_cmd_deg=[0.]*7,
                controller_state=dict(cur=1,cmd=1,err=0), reference_joint_deg=[0.]*7)
    startup = PositionStart(lambda _: POSE)
    assert startup.observe(data, 0.)
    assert startup.anchor == [0.]*7
    assert not pair.start_sample(poses, data, wrist_jog=True).any()
    assert data['controller_cmd_deg'][0] == .11186
    target = [.0002]+[0.]*6
    startup.first_target(target, .01)
    assert not startup.observe(data, .02)
    data.update(rt_frame=2, controller_cmd_deg=target, reference_joint_deg=target)
    assert startup.observe(data, .03) and startup.confirmed
    data.update(position_bootstrap=False)
    assert pair.controller_offset(data)[0] > 0


@pytest.mark.parametrize('fault', ['input','output','missing','timeout','jump','wrong_echo','mode'])
def test_position_first_command_fail_closed(fault):
    from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import PositionStart
    data, _ = _startup_sample(1, .11186)
    data.update(servo_cmd_deg=[0.]*7, controller_state=dict(cur=1,cmd=1,err=0))
    startup = PositionStart(lambda _: POSE)
    assert startup.observe(data, 0.)
    data['rt_frame'] += 1
    if fault == 'input':
        data['controller_cmd_deg'][0] += .01
    if fault == 'output':
        data['servo_cmd_deg'][0] += .06
    if fault == 'missing':
        del data['servo_cmd_deg']
    if fault == 'mode':
        data['controller_state']['cmd'] = 2
    if fault in ('timeout','wrong_echo'):
        startup.first_target([.0002]*7, .01)
        if fault == 'wrong_echo':
            data['controller_cmd_deg'] = [.02]*7
    with pytest.raises(RuntimeError):
        if fault == 'jump':
            startup.first_target([.01]*7, .01)
        else:
            startup.observe(data, .12 if fault == 'timeout' else .02)
    assert not startup.confirmed


def test_position_receiver_waits_for_echo_before_second_increment(monkeypatch):
    import threading
    from unittest.mock import Mock
    from .offline_receiver import receiver
    monkeypatch.setattr(receiver, 'time', SimpleNamespace(monotonic=lambda: .01))
    fb, _ = _startup_sample(1, .11186)
    fb.update(servo_cmd_deg=[0.]*7, controller_state=dict(cur=1,cmd=1,err=0))
    node = receiver.DeltaCtrlNode.__new__(receiver.DeltaCtrlNode)
    node.robot = Mock()
    node.robot.load_feedback.return_value = fb
    node.arm, node.arm_idx, node.start_mode = 'B', 1, 1
    node.lock, node.dcss, node.tcp_anchor = threading.Lock(), None, None
    node.qualification_static_test, node.feedback_fault = False, None
    node.queue_source, node.have_goal, node.pending_guard_hold = 'manual', True, False
    node.ctrl_rate, node.last_manual_time, node.manual_timeout = 200., 0., .12
    node.manual_frame, node.manual_smoothing_s, node.xbox_frames = receiver.FRAME_BASE, 0., True
    node.manual_velocity = [.15,0,0,0,0,0]
    node.max_step_deg, node._check_tactile_guard = 2., lambda: None
    node.position_start = receiver.PositionStart(lambda _: POSE)
    node.position_start.observe(fb, 0.)
    node.cur_joints = node.position_start.anchor.copy()
    node.tk = Mock()
    node.tk.solve_tcp_delta_ik.side_effect = lambda q, *_: (True,[q[0]+.0001]+q[1:],None)
    node.ctrl_loop()
    first = [.0001]+[0.]*6
    node.robot.set_joint_cmd_pose.assert_called_once_with(arm='B', joints=first)
    fb.update(rt_frame=2)
    node.ctrl_loop()
    assert node.robot.set_joint_cmd_pose.call_count == 1
    fb.update(rt_frame=3, controller_cmd_deg=first)
    node.ctrl_loop()
    assert node.position_start.confirmed and node.robot.set_joint_cmd_pose.call_count == 2


@pytest.mark.parametrize('mode', ['hold','back'])
@pytest.mark.parametrize('delay', [0, 3, 6])
def test_fast_position_motion(mode, delay, stick):
    commands, trace = [], []
    replay(mode, commands, trace, stick, position=True, fast=True, delay=delay)
    speeds = np.array([row['speed_mm_s'] for row in trace[1:]])
    assert max(speeds) <= 1.6 and max(speeds) > 1.25
    assert np.max(np.diff(speeds)) <= 3.*.02+1e-9
    assert all(row['speed_mm_s'] <= 1. for row in trace if row['actual_mm'] < .1)
    assert trace[-1]['done'] and trace[-1]['actual_mm'] == pytest.approx(3., abs=.03)
    assert np.dot(trace[-1]['axis'], jog.forward(POSE)) == pytest.approx(-1. if mode=='back' else 1.)
    assert not commands[-1].any()


@pytest.mark.parametrize('mode', ['release', 'stall', 'feedback', 'partial', 'drop'])
def test_fast_position_stop(mode, stick):
    commands, trace = [], []
    with pytest.raises(RuntimeError):
        replay(mode, commands, trace, stick, position=True, fast=True)
    assert len(commands) and not commands[-1].any() and not trace[-1]['done']
    assert max(row['reference_mm']-row['actual_mm'] for row in trace) <= .750001


@pytest.mark.parametrize('fast', [True, False])
def test_position_speed_receiver_mismatch(fast):
    arm = jog.RightArm.__new__(jog.RightArm)
    arm.position_fast = fast
    with pytest.raises(RuntimeError, match='快慢档'):
        arm.update(SimpleNamespace(data=json.dumps(dict(arm='B',position_fast=not fast))))


def test_fast_receiver_wire_limit():
    import threading
    from .offline_receiver import receiver
    node = receiver.DeltaCtrlNode.__new__(receiver.DeltaCtrlNode)
    node.position_fast = node.position_jog = node.xbox_frames = True
    node.qualification_static_test = False
    node.manual_frame, node.manual_command_rate, node.manual_smoothing_s = receiver.FRAME_BASE, 10., 0.
    node.queue_source, node.have_goal = 'manual', False
    node.lock, node.robot, node.kine = threading.Lock(), object(), object()
    node.feedback_fault, node._check_tactile_guard = None, lambda: None
    msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace(label=jog.POSITION_FAST_LABEL)]),
                          data=[0,0,.16,0,0,0])
    assert node._delta_callback(msg, manual=True)['accepted'] and node.have_goal
    assert node.manual_velocity[2] == 1.6
    msg.data[2] = .161
    assert not node._delta_callback(msg, manual=True)['accepted']
    assert not node.have_goal
    msg.data[2] = .08
    msg.layout.dim[0].label = jog.POSITION_LABEL
    assert not node._delta_callback(msg, manual=True)['accepted']
