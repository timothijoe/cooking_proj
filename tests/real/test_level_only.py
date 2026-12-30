"""No SDK, no ROS node, no hardware. Run the wrist-only loop with simulated I/O."""
from types import SimpleNamespace
import time
import numpy as np
import pytest
from cooking.real import level_only as lo
from tools.real.level_practice import synthetic


def replay(start=13.657, fault=None, *, trial=False, gain=1., offset=None):
    state = SimpleNamespace(t=0, angle=start, sent=[], released=False)
    pad = SimpleNamespace(button_map=(311, 318), buttons={}, axes={})
    def poll():
        if fault == 'disconnect' and state.t >= 12:
            return False
        held = () if state.t < 2 or state.released else (311,) if state.t < 4 else (311,318)
        if state.t >= 12:
            if fault == 'release':
                held = (311,)
            if fault == 'stick':
                pad.axes[4] = .7
            if fault == 'X':
                held = (311,318,307)
        buttons = dict.fromkeys(held, True)
        pad.button_events = [(k, k in buttons, False) for k in set(pad.buttons)^set(buttons)]
        pad.buttons = buttons
        return True
    pad.poll = poll
    def feedback():
        fb = synthetic(state.angle)
        if fault == 'rebound' and state.released:
            fb = synthetic(.40)
        if fault == 'settle_drop' and state.released:
            fb['tcp_pose'][1,3] = -1.
        fb.update(controller_state=dict(cur=2,cmd=2,err=0),rt_frame=state.t+1,
                  schema='omi-sdk04-feedback-v1')
        if state.t >= 12:
            if fault == 'stale': fb['host_ns'] = time.time_ns()-400_000_000
            if fault == 'freeze': fb['rt_frame'] -= 1
            if fault == 'drift': fb['tcp_pose'][0,3] = 1.01 if trial else 4.
            if offset is not None:
                fb['tcp_pose'][:3,3] = offset(state.t) if callable(offset) else offset
            if fault == 'offset': fb['tcp_pose'][0,3] = .3
            if fault == 'mode': fb['controller_state']['cur'] = 0
            if fault == 'wrong_arm': fb['arm'] = 'A'
        return state.t/10, fb
    def send(data):
        assert not any(data[3:5]) and 0 <= data[5] <= .050001
        if offset is None or trial:
            assert not any(data[:3])
        else:
            assert np.linalg.norm(data[:3]) <= .020001
        if any(data): assert set(pad.buttons) == {311,318} and not pad.axes
        state.sent.append(data)
        if state.t >= 4 and state.angle <= .25: state.released = True
        state.angle -= gain * data[5]
    def sleep(_):
        state.t += 1
        assert state.t < 410
    lo.run(pad,feedback,send,lambda:True,clock=lambda:state.t/10,sleep=sleep,trial=trial)
    return state


@pytest.mark.parametrize('angle',[0., 7.99, 8.01, 13.657, 15.])
def test_wrist_only_stops_after_recheck(angle):
    state = replay(angle)
    assert state.angle <= .25 and not any(state.sent[-1])
    if angle > 13: assert 250 < state.t < 400


@pytest.mark.parametrize('fault',['disconnect','release','X','stick','freeze','stale','drift','mode','wrong_arm'])
@pytest.mark.parametrize('trial',[False,True])
def test_interrupts(fault, trial):
    with pytest.raises(RuntimeError):
        replay(fault=fault, trial=trial)


def test_angle_block():
    with pytest.raises(RuntimeError,match='超出 15°'):
        replay(15.01)


@pytest.mark.parametrize('offset', [(1.005,0,0), (-.023,-.722,1.080), (0,1.999,0),
                                    (2.,0,0), (1.5,0,1.5), (3.999,0,0)])
def test_only_continuous_allows_extra_drift(offset):
    state = replay(7.903, offset=offset)
    assert state.angle <= .25 and not any(state.sent[-1])
    assert sum(np.linalg.norm(v[:3]) for v in state.sent) <= .800001
    with pytest.raises(RuntimeError, match='中止'):
        replay(7.903, trial=True, offset=offset)


@pytest.mark.parametrize('offset', [(4.,0,0), (3.,0,3.), (0,-4.,0), (0,-1.,0), (0,-1.2,.1)])
def test_continuous_blocks_total_or_downward_drift(offset):
    with pytest.raises(RuntimeError, match='中止'):
        replay(7.903, offset=offset)


def test_downward_limit_and_independent_total_limit():
    from cooking.real.wrist_level import drift_reason
    assert '下降 4.000 mm' in drift_reason([0., -4., 0.], continuous=True)
    assert '限值 4 mm' in drift_reason([0., 4., 0.], continuous=True)
    assert '限值 4 mm' in drift_reason([3., -3., 0.], continuous=True)
    assert '限值 1 mm' in drift_reason([0., -1., 0.])
    assert drift_reason([0., -3.999, 0.], continuous=True) is None
    assert drift_reason([0., float('nan'), 0.], continuous=True)


def test_fast_reversal_stops_even_inside_total_limit(capsys):
    # Use the last two measured Y offsets, with synthetic timing and other axes.
    def reversal(t):
        return (0., .743 if t < 17 else -1.015, 0.)
    with pytest.raises(RuntimeError, match='中止'):
        replay(7.92, offset=reversal)
    assert '下降 1.758 mm' in capsys.readouterr().out


def test_slow_drift_uses_hold_origin_and_rolling_window():
    def drift(t):
        return (0., -min(3.999, .05 * (t-12)), 0.)
    assert replay(5.72, offset=drift).angle <= .25


def test_slow_drop_at_four_mm_stops_on_position(capsys):
    with pytest.raises(RuntimeError, match='中止'):
        replay(5.72, offset=lambda t: (0., -.05 * (t-12), 0.))
    assert '下降 4.000 mm，限值 4 mm' in capsys.readouterr().out


def test_continuous_checks_settling_and_cannot_enable_hand():
    with pytest.raises(RuntimeError, match='中止'):
        replay(1., fault='settle_drop')
    with pytest.raises(ValueError):
        lo.LevelGate(continuous=True)


def test_one_hold_reports_and_exits(capsys):
    state = replay(13.482)
    log = capsys.readouterr().out
    assert log.count('圆盖调平，起始倾角') == 1
    assert '单次调平完成，倾角 13.482°' in log
    assert '采样最大值 0.000 mm' in log
    assert state.released and state.angle <= .25 and not any(state.sent[-1])


def test_one_hold_rejects_rebound_without_rearming(capsys):
    with pytest.raises(RuntimeError, match='复核倾角 0.400° 超出容差'):
        replay(1., fault='rebound')
    assert capsys.readouterr().out.count('ready  单独按住 RB') == 1


@pytest.mark.parametrize('gain,reason', [(0., '无进展'), (-1., '反向增大'), (.5, '超时')])
def test_continuous_stop_conditions(gain, reason):
    with pytest.raises(RuntimeError, match=reason):
        replay(13.482, gain=gain)


@pytest.mark.parametrize('gain',[0.,1.,2.])
def test_trial_stops_once_even_when_held(gain, capsys):
    state = replay(13.665, fault='offset', trial=True, gain=gain)
    active = [i for i, v in enumerate(state.sent) if any(v)]
    assert 0 < len(active) <= (6 if gain == 2 else 10)
    assert active == list(range(active[0],active[-1]+1))
    assert len(state.sent) - active[-1] >= 7
    assert sum(v[5] for v in state.sent) <= .2500001
    assert '试调复核' in capsys.readouterr().out


def test_trial_direction_and_bounds():
    with pytest.raises(RuntimeError,match='试调异常'):
        replay(trial=True, gain=-1.)
    with pytest.raises(RuntimeError,match='已在调平容差内'):
        replay(.2, trial=True)
    with pytest.raises(RuntimeError,match='超出 15°'):
        replay(15.01, trial=True)
    assert replay(.3, trial=True).angle <= .25


def test_poll_ignores_executor_wakeup_without_callback():
    r = lo.FeedbackReader()
    r.receive(SimpleNamespace(data='{"rt_frame": 10}'))
    calls = []
    def spin(timeout):
        calls.append(timeout)
        if len(calls) == 2:
            r.receive(SimpleNamespace(data='{"rt_frame": 110}'))
    assert r.read(spin, clock=lambda: 0.)[1]['rt_frame'] == 110
    assert len(calls) == 2


@pytest.mark.parametrize('late', [False, True])
def test_poll_rejects_missing_or_late_callback(late):
    r = lo.FeedbackReader()
    r.receive(SimpleNamespace(data='{"rt_frame": 10}'))
    now = 0.
    def spin(timeout):
        nonlocal now
        now += timeout + .001
        if late:
            r.receive(SimpleNamespace(data='{"rt_frame": 110}'))
    with pytest.raises(RuntimeError, match='超时'):
        r.read(spin, clock=lambda: now)
