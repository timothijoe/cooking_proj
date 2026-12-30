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


def replay(mode, commands, trace, stick):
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

    def publish(msg):
        assert msg.layout.dim[0].label == 'xbox:base'
        d = np.array(msg.data)
        assert np.linalg.norm(d) <= .1000001 and not d[[1, 3, 4, 5]].any()
        commands.append(d)

    def advance(dt):
        now[0] += dt
        if commands and mode != 'no_reference':
            # Receiver holds last velocity. Manual rate 10 Hz, independent of sender refresh.
            movement = commands[-1][:3]*10.*dt
            poses[1, :3, 3] += movement
            if mode != 'stall':
                poses[0, :3, 3] += movement

    def sample(timeout=.08):
        t = now[0]
        data['host_ns'] = jog.time.time_ns()
        data['rt_frame'] = data.get('rt_frame', 0)+1
        data['servo_cmd_deg'] = data['q_deg']
        data['tcp_pose'], data['reference_tcp_pose'] = poses.tolist()
        pad.buttons[311] = t >= .04
        pad.axes[4] = -1. if t >= .12 else 0.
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
