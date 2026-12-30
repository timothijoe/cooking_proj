from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real import flat_home as h
from cooking.real.fingers_only import height_report


def offset(x=0., y=0., z=0., deg=0.):
    p = h.HOME.copy()
    p[:3,3] += [x,y,z]
    return rotate(p,deg)


def rotate(p, deg):
    a = np.radians(deg)
    c,s = np.cos(a), np.sin(a)
    p[:3,:3] = np.array([[c,-s,0],[s,c,0],[0,0,1]]) @ p[:3,:3]
    return p


def feedback(p):
    return dict(valid=True,arm='B',control_armed=True,calib_mode='identity',
                frame='sdk_base',pose_unit='mm',host_ns=1,rt_frame=1,
                controller_state=dict(cur=2,cmd=2,err=0),
                controller_tool=dict(tool_kine=[0]*6,tool_dyna=h.pair.TOOL),
                tcp_pose=p,reference_tcp_pose=p,
                schema='omi-sdk04-feedback-v1',q_deg=h.JOINTS,reference_joint_deg=h.JOINTS,
                envelope_radius_mm=100.,envelope_anchor_mm=h.HOME[:3,3],
                jacobian_rows='v_m_per_rad,w_rad_per_rad',jacobian=np.eye(6,7))


def test_preview_and_pad_height():
    p = h.validate(feedback(h.HOME),0,2)
    assert h.preview(feedback(p),h.CPLUS_RAD)
    z = h.pad_heights(h.CPLUS_RAD,p)
    np.testing.assert_allclose(z,[62.426,61.979,62.166],atol=.002)
    np.testing.assert_allclose(h.pad_heights(h.CPLUS_RAD,offset(y=2)), z+2)
    assert '+0.45 mm' in height_report(h.CPLUS_RAD,SimpleNamespace(tcp=p))
    assert not h.preview(feedback(offset(5)),h.CPLUS_RAD)


@pytest.mark.parametrize('p',[offset(15.1),offset(y=-4.1),offset(deg=2.1)])
def test_local_only(p):
    with pytest.raises(RuntimeError):
        h.validate(feedback(p),0,2)


@pytest.mark.parametrize('changes',[dict(rt_frame=0),dict(host_ns=-100000000),
    dict(arm='A'),dict(calib_mode='other'),dict(control_fault=True),dict(walk_tag='step'),
    dict(reference_tcp_pose=offset(5)),dict(jacobian=np.zeros((6,7)))])
def test_invalid_feedback(changes):
    with pytest.raises(RuntimeError):
        h.validate(feedback(h.HOME)|changes,0,2)


def drive(p,commands,interrupt='', *, retreat=False, at=.35, trace=None, move=None):
    now = [0.]
    def sleep(dt):
        now[0] += dt
    pad = SimpleNamespace(button_map=[h.RB,h.LB], axes={2:-1,5:-1}, buttons={})
    def poll():
        pad.button_events = []
        if .05 < now[0] < .15:
            pad.button_events = [(h.RB,1,False)]
        if .15 < now[0] < .25:
            pad.button_events = [(h.LB,1,False)]
        if now[0] >= at and interrupt:
            if interrupt=='disconnect':
                return False
            pad.button_events = [(interrupt,0,False)]
        for k,v,_ in pad.button_events:
            pad.buttons[k]=v
        return True
    pad.poll = poll
    def send(data):
        commands.append(data)
        assert np.linalg.norm(data[:3]) <= .100001
        assert np.linalg.norm(data[3:]) <= .025001
        np.testing.assert_allclose(data[3:5],0.,atol=1e-10)
        p[:3,3] += data[:3]
        rotate(p,data[5])
    def sample():
        sample.feedback = dict(host_ns=round(now[0]*1e9),tcp_pose=p.tolist(),reference_tcp_pose=p.tolist(),
                               envelope_anchor_mm=h.HOME[:3,3])
        return p.copy()
    h.run(sample,pad,send,lambda:True,origin=p.copy(),retreat=retreat,trace=trace,move=move,
          clock=lambda:now[0],sleep=sleep)


@pytest.mark.parametrize('p',[offset(6,1,-3,1.5),offset(deg=-1.2),offset(-14,3)])
def test_closed_loop(p):
    commands = []
    drive(p,commands)
    assert h.arrived(p)
    assert commands[0] == h.ZERO and commands[-6:] == [h.ZERO]*6


def test_arrived_does_not_publish():
    commands = []
    drive(offset(.48,deg=.06),commands)
    assert commands == []


@pytest.mark.parametrize('event',[h.RB,h.LB,'disconnect'])
def test_stop_on_release_or_disconnect(event):
    commands = []
    with pytest.raises(RuntimeError):
        drive(offset(3),commands,event)
    assert any(commands[-2]) and commands[-1] == h.ZERO


def test_no_progress_and_settle():
    p = offset(2)
    task = h.Return(p,0.)
    with pytest.raises(RuntimeError,match='持续接近'):
        for i in range(22):
            task.tick(p,.1*i)
    task = h.Return(offset(.85),0.)
    assert task.tick(offset(.7),.1) == h.ZERO
    with pytest.raises(RuntimeError,match='复核超差'):
        task.tick(offset(.8),.2)
    with pytest.raises(RuntimeError,match='超时'):
        h.Return(p,0.).tick(p,.25)


@pytest.mark.parametrize('start', [offset(), offset(-.03,-.44,-.09,.06), offset(0,.4,.45,-.14)])
def test_retreat_once_from_actual_to_standard(start):
    p = start.copy()
    assert not h.preview(feedback(p), h.CPLUS_RAD, retreat=True)
    goal = h.retreat_goal(p)
    np.testing.assert_allclose(h.pose_delta(p,goal), [0,0,5,0,0,0],atol=1e-10)
    commands = []
    drive(p, commands, retreat=True)
    trace = np.asarray(commands)
    z = trace[:,2].cumsum()
    assert 4.75 <= z.max() <= 5.
    turning = np.argmax(z)
    assert not trace[:turning+1,[0,1,3,4,5]].any()
    assert np.all(trace[:turning+1,2] >= 0.)
    assert not trace[turning+1:turning+7].any()
    assert np.all(trace[turning+1:,2] <= 0.)
    assert not trace[-6:].any()
    assert h.error(p)[1] <= .25 and h.error(p)[2] <= .07


def test_retreat_recorded_turn_requires_full_verification():
    # SDK base deltas from the 20:00 trial, starting at the first in-band frame.
    path = [(.0175,-.0686,4.7619,.0352), (.0248,-.0679,4.8363,.0364),
            (.0390,-.0756,4.9305,.0412), (.0468,-.0705,4.9700,.0418),
            (.0510,-.0700,5.0007,.0432), (.0611,-.0667,5.0402,.0455),
            (.1024,-.0126,5.0769,.0500)]
    trip = h.RoundTrip(h.HOME,0.)
    for i,entry in enumerate(path):
        assert trip.outbound
        assert trip.tick(offset(*entry), (i+1)*.10001) == h.ZERO
    assert not trip.outbound and not trip.done
    assert trip.tick(offset(.1038,-.0123,5.0915,.0513),.8)[2] < 0
    assert trip.leg.tick(offset(z=.25),.9) == h.ZERO


def test_retreat_boundary_and_angle_guards():
    trip = h.RoundTrip(h.HOME,0.)
    assert trip.tick(offset(z=4.749),.1)[2] > 0
    assert trip.tick(offset(z=4.75,deg=.071),.2)[5] < 0
    assert trip.leg.stop is None
    assert trip.tick(offset(z=4.75),.3) == h.ZERO
    with pytest.raises(RuntimeError, match='复核超差'):
        trip.tick(offset(z=4.749),.4)


@pytest.mark.parametrize('event',[h.RB,h.LB,'disconnect'])
@pytest.mark.parametrize('at',[.35,6.15,10.])
def test_retreat_stop_no_automatic_return(at,event):
    cmds = []
    p = offset()
    with pytest.raises(RuntimeError):
        drive(p,cmds,event,retreat=True,at=at)
    assert cmds[-1] == h.ZERO
    assert p[2,3] > h.HOME[2,3]
    if at < 7:
        assert np.min(np.asarray(cmds)[:,2]) >= 0


def test_retreat_rejects_wrong_start_and_path():
    for p in (offset(.76),offset(deg=.16)):
        with pytest.raises(RuntimeError,match='往返须从'):
            h.RoundTrip(p,0.)
    for p in (offset(z=-1.1),offset(z=5.5),offset(y=1.1),offset(deg=.4)):
        with pytest.raises(RuntimeError):
            h.RoundTrip(h.HOME,0.).tick(p,.1)


@pytest.mark.parametrize('event', ['axes','release-repress','wrong','stale'])
def test_retreat_interruption_requests_stop(event):
    p = h.HOME.copy()
    cmds = []
    t = [0]
    pad = SimpleNamespace(button_map=[h.RB,h.LB],axes={},buttons={},button_events=[])
    def sample():
        t[0] += 1
        if t[0] == 5 and event == 'stale':
            raise RuntimeError('stale')
        sample.feedback = feedback(p)
        return p
    def poll():
        pad.button_events = {2:[(h.RB,1,False)],3:[(h.LB,1,False)]}.get(t[0],[])
        if t[0] == 5:
            if event == 'axes':
                pad.axes[0] = -.192
            elif event == 'release-repress':
                pad.button_events = [(h.LB,0,False),(h.LB,1,False)]
            elif event == 'wrong':
                pad.button_events = [(304,1,False)]
        for k,v,_ in pad.button_events:
            pad.buttons[k] = v
        return True
    pad.poll = poll
    with pytest.raises(RuntimeError):
        h.run(sample,pad,cmds.append,lambda:True,origin=p,retreat=True,
              clock=lambda:t[0]*.1,sleep=lambda _:None)
    assert len(cmds) == 3 and cmds[0] == cmds[-1] == h.ZERO and cmds[1][2] > 0


def test_stalled_retreat_keeps_actual_and_reference_separate(tmp_path,monkeypatch,capsys):
    import json
    trace = h.RetreatTrace()
    commands = []
    t = [0]
    pad = SimpleNamespace(button_map=[h.RB,h.LB], axes={},buttons={})
    def poll():
        pad.button_events = {2:[(h.RB,1,False)],3:[(h.LB,1,False)]}.get(t[0],[])
        for k,v,_ in pad.button_events:
            pad.buttons[k] = v
        return True
    pad.poll = poll
    def sample():
        t[0] += 1
        p = offset(z=-.012 if t[0] > 3 else 0.)
        ref = offset(z=-1.98+sum(c[2] for c in commands))
        sample.feedback = dict(host_ns=t[0],rt_frame=t[0],tcp_pose=p.tolist(),
                               reference_tcp_pose=ref.tolist())
        return p
    with pytest.raises(RuntimeError,match='没有持续接近'):
        h.run(sample,pad,commands.append,lambda:True,origin=h.HOME,retreat=True,trace=trace,
              clock=lambda:t[0]*.1,sleep=lambda _:None)
    assert commands[-1] == h.ZERO and all(c[2]>=0 for c in commands)
    assert trace.rows[0]['rt_frame'] == 3
    advance = sum(c[2] for c in commands)
    assert 0.5 < advance < .63
    assert '实测 ΔZ -0.012' in trace.summary() and f'参考 ΔZ {advance:+.3f}' in trace.summary()
    assert trace.rows[-1]['added_lag_mm'] <= .63
    path = tmp_path/'trace.json'
    monkeypatch.setattr(h,'recording',lambda name:path)
    trace.save()
    assert json.loads(path.read_text()) == trace.rows
    assert '参考减实测' in capsys.readouterr().out


def test_home_only_diagnostics(tmp_path,monkeypatch,capsys):
    trace = h.RetreatTrace(retreat=False)
    p = offset(-.08,-.41,5.33)
    drive(p,[],trace=trace)
    assert h.arrived(p)
    monkeypatch.setattr(h,'recording',lambda name:tmp_path/name)
    trace.save()
    assert len(list(tmp_path.glob('flat_home_*.json'))) == 1
    assert '回位中，实测 ΔZ -' in capsys.readouterr().out


def test_start_window_checks_pose_bias_and_j2():
    for axis in range(4):
        window = h.StartWindow()
        for _ in range(99):
            assert not window.add(h.HOME,h.HOME,np.zeros(3),np.zeros(3))
        rows = [offset(),offset(),np.zeros(3),np.zeros(3)]
        if axis < 2:
            rows[axis][1,3] += .11
        else:
            rows[axis][0] += .11
        with pytest.raises(RuntimeError):
            window.add(*rows)
    window = h.StartWindow()
    for _ in range(100):
        stable = window.add(h.HOME,h.HOME,np.zeros(3),np.zeros(3))
    assert stable


def test_initial_bias_is_distinct_from_new_lag():
    trip = h.RoundTrip(h.HOME,0.,reference=offset(y=1.1))
    assert trip.tick(h.HOME,.1,reference=offset(y=1.1))[2] > 0
    assert trip.leg.path.lag == 0
    with pytest.raises(RuntimeError,match='缺少接收端参考'):
        trip.tick(h.HOME,.2)
    with pytest.raises(RuntimeError,match='禁止叠加'):
        h.Return(offset(z=5.2),0.,reference=offset(y=1.,z=3.6))


def test_lag_pause_requires_recovery_and_ramps_again():
    task = h.RoundTrip(h.HOME,0.,reference=h.HOME)
    ref = offset(z=.7)
    assert task.tick(h.HOME,.1,reference=ref)==h.ZERO
    assert task.tick(offset(z=.2),.2,reference=ref)==h.ZERO
    assert task.tick(offset(z=.23),.3,reference=ref)[2] == pytest.approx(.015)
    with pytest.raises(RuntimeError,match='新增跟踪偏差'):
        task.tick(offset(z=.23),.4,reference=offset(z=1.1))
    assert task.outbound


def test_lag_timeout_and_unacknowledged_increments():
    task = h.RoundTrip(h.HOME,0.,reference=h.HOME)
    with pytest.raises(RuntimeError,match='暂停 1 秒'):
        for i in range(1,13):
            assert task.tick(h.HOME,i/10,reference=offset(z=.7)) == h.ZERO
    task = h.Return(offset(z=5.),0.,reference=offset(z=5.))
    for i in range(1,20):
        task.tick(offset(z=5.),i/10,reference=offset(z=5.))
    assert .5 < task.path.sent <= .63


def test_in_band_but_reference_has_not_settled():
    task = h.RoundTrip(h.HOME,0.,reference=h.HOME)
    for i in range(1,10):
        assert task.tick(offset(z=4.8),i/10,reference=offset(z=5.1)) == h.ZERO
        assert task.outbound
    for i in range(10,17):
        assert task.tick(offset(z=4.99),i/10,reference=offset(z=5.1)) == h.ZERO
    assert not task.outbound
    np.testing.assert_allclose(task.leg.path.baseline, np.zeros(3))
    assert task.leg.path.length == pytest.approx(5.1)


@pytest.mark.parametrize('pitch',[0.,.15,.4,.6])
def test_limit_includes_lateral_lag_and_watchdog(pitch):
    start = h.HOME.copy()
    task = h.RoundTrip(start,0.,reference=start)
    ref = offset(z=.02)
    p = offset(x=pitch)
    for i in range(1,15):
        step = task.tick(p,i/10,reference=ref)[2]
        # With stationary feedback, bound the projected nominal command and
        # separately the velocity held for the entire receiver watchdog.
        assert np.hypot(pitch,ref[2,3]-start[2,3]+step) <= .630001
        assert np.hypot(pitch,ref[2,3]-start[2,3]+step*.25*h.RATE) < .85
        ref[2,3] += step


def test_reference_stays_on_fixed_path_and_in_range():
    for ref in (offset(x=.31),offset(z=-.16),offset(z=5.16)):
        task = h.RoundTrip(h.HOME,0.,reference=h.HOME)
        with pytest.raises(RuntimeError,match='固定'):
            task.tick(ref,.1,reference=ref)


@pytest.mark.parametrize('distance',[1., 2.5, 5., 10.])
def test_wrist_back_one_way_from_actual_mounted_pose(distance):
    p = offset(x=1.,z=2.,deg=1.)
    start = p.copy()
    move = h.SingleMove(distance)
    commands = []
    trace = h.RetreatTrace(retreat=False)
    drive(p, commands, move=move, trace=trace)
    travel = p[:3,3]-start[:3,3]
    target = -start[:3,2]*distance
    assert np.linalg.norm(travel-target) <= min(.2*distance,1.)
    assert travel[0] < 0 and travel[2] > 0 and abs(travel[1]) > .001
    assert not np.any(np.asarray(commands)[:,3:])
    assert np.min(np.asarray(commands)[:,:3] @ target) >= 0
    assert commands[-6:] == [h.ZERO]*6
    assert trace.prefix == 'wrist_back' and '实退' in trace.summary()


@pytest.mark.parametrize('distance',[-20., 0., .01, 10.1, float('nan'), float('inf')])
def test_distance_requires_positive_local_mm(distance):
    with pytest.raises(ValueError):
        h.SingleMove(distance)


def test_wrist_back_bounds_and_receiver():
    move = h.SingleMove(5.)
    p = offset(z=12.)
    with pytest.raises(RuntimeError,match='局部范围'):
        move.goal(p,feedback(p))
    fb = feedback(h.HOME)
    with pytest.raises(RuntimeError,match='工作空间'):
        h.validate(fb,0,2,radius=h.pair.RADIUS)
    fb['envelope_radius_mm'] = h.pair.RADIUS
    h.validate(fb,0,2,radius=h.pair.RADIUS)
    fb['envelope_anchor_mm'] = h.HOME[:3,3]-[0,0,17]
    with pytest.raises(RuntimeError,match='边界'):
        move.goal(h.HOME,fb)


@pytest.mark.parametrize('move,remaining',[(h.SingleMove(5),.89),(h.SingleMove(),2.7)])
def test_stalled_but_inside_position_tolerance(move,remaining):
    p = offset(z=6.)
    goal = move.goal(p,feedback(p))
    task = h.Return(p,0.,goal=goal,move=move)
    direction = (goal[:3,3]-p[:3,3])/task.path.length
    p[:3,3] = goal[:3,3]-remaining*direction
    for i in range(1,18):
        cmd = task.tick(p,.1*i)
        if task.done:
            break
    assert task.done and cmd == h.ZERO and task.verified_since >= .6


@pytest.mark.parametrize('move', [h.SingleMove(5.), h.SingleMove()])
def test_never_count_no_motion_or_release_as_arrival(move):
    p = offset(z=6.)
    task = h.Return(p,0.,goal=move.goal(p,feedback(p)),move=move)
    with pytest.raises(RuntimeError,match='平移没有持续接近'):
        for i in range(1,22):
            task.tick(p,.1*i)
    assert not task.done
    commands = []
    with pytest.raises(RuntimeError,match='松开'):
        drive(p,commands,h.RB,move=move)
    assert commands[-1] == h.ZERO


def test_relaxed_home_spherical_tolerance_and_no_early_trigger():
    move = h.SingleMove()
    p = offset(1.,2.,1.)
    assert move.satisfied(p) and not h.arrived(p)
    assert not move.satisfied(offset(2.,2.,2.))
    assert not move.satisfied(offset(deg=.2))
    commands = []
    drive(p,commands,move=move)
    assert not commands
    p = offset(z=9.)
    drive(p,commands,move=move)
    assert move.satisfied(p) and commands[-1] == h.ZERO


def test_loaded_slow_near_can_keep_making_progress_past_25_seconds():
    p = offset(z=5.5)
    task = h.Return(p,0.,move=h.SingleMove())
    for i in range(1,600):
        p[2,3] = h.HOME[2,3] + max(.65, 5.5-.01*i)
        task.tick(p,.1*i)
        if task.done:
            break
    assert task.done and task.stop > 25. and h.SingleMove().satisfied(p)
    assert h.Return(p,0.).timeout == 25.


def follow_wait():
    start = h.HOME.copy()
    move = h.SingleMove(5.)
    goal = move.goal(start, feedback(start))
    task = h.Return(start, 0., goal=goal, reference=start, move=move)
    ref = start.copy()
    # Near the observed 0.642 mm gap, below the original 0.65 mm pause.
    for i in range(1,14):
        ref[:3,3] = start[:3,3]+task.path.direction*(.642*i/13)
        cmd = task.tick(start, i*.1, reference=ref)
    assert task.waiting_since == pytest.approx(1.3) and cmd == h.ZERO
    return task,start,ref


def test_starved_following_no_blind_retry():
    task,p,ref = follow_wait()
    sent = task.path.sent
    for i in range(14,33):
        assert task.tick(p, i*.1, reference=ref) == h.ZERO
    with pytest.raises(RuntimeError,match='未完成'):
        task.tick(p,3.31,reference=ref)
    assert task.path.sent == sent and not task.done


def test_late_following_ramps_from_low_speed_after_three_samples():
    task,p,ref = follow_wait()
    for i in range(14,21):
        assert task.tick(p,i*.1,reference=ref) == h.ZERO
    p[:3,3] += .25*task.path.direction
    rotate(p,.04)  # observed residual used to cancel .16 mm of accepted progress
    for i in range(21,23):
        assert task.tick(p,i*.1,reference=ref) == h.ZERO
    cmd = task.tick(p,2.3,reference=ref)
    assert task.waiting_since is None and np.linalg.norm(cmd[:3]) == pytest.approx(.015)
    np.testing.assert_allclose(cmd[:3],.015*task.path.direction)
    assert task.path.lag == pytest.approx(.392)


def test_retracting_reference_without_measured_progress_never_restarts():
    task,p,ref = follow_wait()
    ref[:3,3] -= .25*task.path.direction
    for i in range(14,30):
        assert task.tick(p,i*.1,reference=ref) == h.ZERO
    assert task.waiting_since is not None and not task.done


def test_guard_during_follow_wait():
    task,p,ref = follow_wait()
    ref[:3,3] += .25*task.path.direction
    with pytest.raises(RuntimeError,match='新增跟踪偏差'):
        task.tick(p,1.4,reference=ref)


@pytest.mark.parametrize('release',[h.RB,h.LB])
def test_release_while_waiting_stops_without_restart(release):
    p = h.HOME.copy()
    pad = SimpleNamespace(button_map=[h.RB,h.LB],axes={},buttons={})
    commands = []
    t = [0]
    ref = p.copy()
    def sample():
        i = t[0]
        if i >= 3:
            ref[:3,3] = p[:3,3]-p[:3,2]*(.642*min(13,i-2)/13)
        sample.feedback = dict(tcp_pose=p.tolist(),reference_tcp_pose=ref.tolist(),
                               envelope_anchor_mm=h.HOME[:3,3],host_ns=i*100000000)
        return p.copy()
    def poll():
        pad.button_events = {1:[(h.RB,1,False)],2:[(h.LB,1,False)],
                             19:[(release,0,False)]}.get(t[0],[])
        for k,v,_ in pad.button_events:
            pad.buttons[k]=v
        return True
    pad.poll = poll
    trace = h.RetreatTrace(retreat=False)
    with pytest.raises(RuntimeError,match='松开'):
        h.run(sample,pad,commands.append,lambda:True,origin=p,move=h.SingleMove(5),
              trace=trace,clock=lambda:t[0]/10,sleep=lambda dt:t.__setitem__(0,t[0]+1))
    assert trace.rows[-2]['waiting_for_feedback']
    assert commands[-5:] == [h.ZERO]*5


def wrist_with_lag(*, moving=True, j4=0., lead=.68):
    start = h.HOME.copy()
    move = h.SingleMove(5.)
    task = h.Return(start,0.,goal=move.goal(start,feedback(start)),move=move,reference=start)
    fb = feedback(start)
    fb['controller_cmd_deg'] = h.JOINTS.copy()
    fb['controller_cmd_deg'][3] += j4
    fb['reference_joint_deg'] = fb['controller_cmd_deg'].copy()
    p,ref = start.copy(),start.copy()
    for i in range(1,11):
        along = .04*i if moving else 0.
        p[:3,3] = start[:3,3]+task.path.direction*along
        ref[:3,3] = start[:3,3]+task.path.direction*(along+lead*i/10.)
        command = task.tick(p,i*.1,reference=ref,feedback=fb)
    return task,p,ref,fb,command


def test_wrist_extra_lead_is_effective_but_slow_and_revocable():
    task,p,ref,fb,cmd = wrist_with_lag()
    assert task.path.lead_limit == .75
    assert np.linalg.norm(cmd[:3]) == pytest.approx(.025)
    assert task.path.lag > .63 and task.path.paused is None
    # A stalled sample must immediately restore the original band.
    assert task.tick(p,1.1,reference=ref,feedback=fb) == h.ZERO
    assert task.path.lead_limit == .63


@pytest.mark.parametrize('params',[dict(moving=False),dict(j4=-.1471),dict(j4=-.17091)])
def test_no_extra_lead_on_stall_or_low_joint_margin(params):
    task,_,_,_,cmd = wrist_with_lag(**params)
    assert task.path.lead_limit == .63 and cmd == h.ZERO


@pytest.mark.parametrize('lag',[.50,.61,.63,.65,.7,.74,.75,.78])
def test_wrist_dynamic_lead_reserves_feedback_and_watchdog(lag):
    task,_,_,_,cmd = wrist_with_lag(lead=lag)
    v = np.linalg.norm(cmd[:3])*h.RATE
    assert lag+v*(.25+.08) < .85
    if lag >= .75:
        assert v == 0
    else:
        assert lag+v/h.RATE <= .75
    if lag >= .77:
        assert task.path.paused is not None


def test_wrist_abort_unchanged_despite_progress():
    task,p,ref,fb,_ = wrist_with_lag()
    p[:3,3] += task.path.direction*.04
    ref[:3,3] += task.path.direction*.23
    with pytest.raises(RuntimeError,match='0.85'):
        task.tick(p,1.1,reference=ref,feedback=fb)


def test_wrist_initial_bias_is_distinct_from_added_lag(capsys):
    p = h.HOME.copy()
    fb = feedback(p)
    ref = p.copy()
    ref[:3,3] += 1.626*p[:3,2]
    fb['reference_tcp_pose'] = ref
    move = h.SingleMove(5.)
    h.preview(fb,h.CPLUS_RAD,move=move)
    assert '参考减实测 -1.626 mm' in capsys.readouterr().out
    trace = h.RetreatTrace(retreat=False)
    trace.prefix = 'wrist_back'
    trace.observe(fb)
    trace.rows[0].update(back_mm=5.,goal=move.goal(p,fb))
    ref2 = ref.copy()
    ref2[:3,3] -= .622*p[:3,2]
    trace.observe(dict(fb,reference_tcp_pose=ref2))
    assert '参考减实测 -1.004 mm' in trace.summary()
