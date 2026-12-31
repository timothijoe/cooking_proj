"""No devices. Exercise the persistent sender, actual ROS callback and 200 Hz loop."""
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from cooking.real import cplus_control as cc
from cooking.real.poses.cplus import HOVER_1908_RAD
from tools.real import position_home_sim
from .offline_receiver import receiver as rx


def test_exclusive_routes():
    route = rx.cplus_control.route
    walk = rx.cplus_control.walk_segment()
    walk.set_live_anchor(cc.home.HOME)
    q = cc.home.JOINTS
    hold = rx.cplus_control.PositionHome().prefix
    x,y = rx.cplus_control.WALK,rx.cplus_control.RETURN
    go = [0.01,0,0,0,0,0]
    axis = -cc.jog.forward(cc.home.HOME)
    step = [*(axis*.015),0,0,0]
    def submit(active,label,data,n):
        return route(active,label,data,n,q,cc.home.HOME)
    assert not submit(walk,hold+'1:1',go,1)
    assert not submit(walk,'xbox:cplus-repeat-50:1:2',step,2)
    assert submit(walk,x+'3:3',step,3) is walk
    assert not submit(walk,y+'4:4',go,4)
    assert submit(walk,x+'3:5',[0]*6,5)
    assert not submit(walk,y+'3:6',go,6)
    home = submit(walk,y+'7:7',go,7)
    assert home and not submit(home,x+'8:8',step,8)
    assert submit(home,y+'7:9',[0]*6,9)
    assert not submit(home,y+'7:10',go,10)
    assert not route(home,x+'11:11',step,11,q+1.,cc.home.HOME)
    assert submit(home,x+'12:12',step,12).halves == 1


@pytest.mark.parametrize('fast,interrupt,height',[(False,False,False),(True,False,False),
                                                  (True,True,False),(False,False,True),
                                                  (False,False,'manual'),(False,False,'low'),
                                                  (True,False,'raise_air'),(True,False,'air'),(True,True,'air'),(True,False,'fruit'),
                                                  (True,False,'fruit_resume'),(True,False,'air_two'),(True,False,'fruit_early'),
                                                  (True,False,'fruit_stale'),(True,False,'fruit_diagonal'),
                                                  (True,False,'surface'),(True,True,'surface'),(True,False,'return'),
                                                  (True,False,'resume'),(True,False,'low_preset'),(True,False,'ten'),(False,False,'two')])
def test_persistent_exchange(monkeypatch,fast,interrupt,height,tmp_path):
    # One simulated degree moves the flange 8 mm along the walk direction.
    origin = cc.home.HOME
    axis = -cc.jog.forward(origin)
    def fk(q):
        a = origin.copy()
        a[:3,3] += (q[1]-cc.home.JOINTS[1])*8*axis
        a[1,3] += (q[0]-cc.home.JOINTS[0])*8
        return a.tolist()
    node = rx.DeltaCtrlNode.__new__(rx.DeltaCtrlNode)
    node.position_combo = node.position_jog = node.xbox_frames = True
    returning = height == 'return'
    low_preset = height == 'low_preset'
    prior = 6 if height in ('fruit_resume','fruit_early') else 0
    prior_mm = 29.820 if prior else 0.
    diagonal = height=='fruit_diagonal'
    if diagonal:
        prior, prior_mm = 2, 9.998
    rounds = {'ten':10,'two':2,'fruit':10,'fruit_resume':4,'air_two':2}.get(height,1)
    resume = height == 'resume'
    raising = height=='raise_air'
    orange = raising or diagonal or height in ('air','air_two','fruit','fruit_resume','fruit_early','fruit_stale')
    surface = orange or resume or returning or low_preset or height == 'surface' or rounds>1
    manual = surface or height in ('manual','low')
    low = height == 'low'
    node.manual_height = manual
    node.segment = rx.cplus_height.HeightSegment(manual=True) if manual else rx.cplus_control.walk_segment()
    node.combo_home_tcp = origin.tolist()
    node.segment.set_live_anchor(origin)
    node.envelope_radius_mm = cc.MANUAL_ENVELOPE if manual else 52.
    node.manual_frame, node.manual_command_rate, node.manual_smoothing_s = rx.FRAME_BASE,10.,0.
    node.arm, node.arm_idx, node.start_mode = 'B',1,1
    node.queue_source, node.have_goal = 'manual',False
    node.lock, node.dcss = threading.Lock(),None
    node.qualification_static_test, node.feedback_fault = False,None
    node.ctrl_rate, node.manual_timeout = 200.,.06
    node.max_step_deg, node._check_tactile_guard = 2.,lambda: None
    node.get_logger, node.hil_finish = Mock(),Mock()
    node.robot, node.tk, node.kine = Mock(),Mock(),Mock()
    node.cur_joints = cc.home.JOINTS.tolist()
    if manual and not returning:
        node.cur_joints[0] -= (65. if low else 50.608 if low_preset else 29.82)/8.
    if orange:
        node.cur_joints[0] = cc.home.JOINTS[0]+(29.3 if raising else 29.7)/8.
    if prior:
        node.cur_joints[0] = cc.home.JOINTS[0]-(.012 if diagonal else 22.57)/8.
        node.cur_joints[1] += prior_mm/8.
        node.segment.halves = prior*2
    if resume:
        node.cur_joints[0] = cc.home.JOINTS[0]-40.613/8.
        node.cur_joints[1] += 4.908/8.
        node.segment.halves = 2
    node.pending_guard_hold = False
    node.kine.fk.side_effect = fk
    node.position_start = rx.PositionStart(fk)
    node.tcp_anchor = origin[:3,3].tolist()
    def ik(q,dt,*args):
        new = list(q)
        new[1] += (dt@axis)/8.
        new[0] += dt[1]/8.
        return True,new,None
    node.tk.solve_tcp_delta_ik.side_effect = ik
    arm = cc.Arm.__new__(cc.Arm)
    if orange:
        arm.orange = "fruit" if height.startswith("fruit") else "air"
    arm.fast_15 = fast
    arm.height_mode = bool(height)
    arm.manual_height = manual
    if manual:
        arm.home_prefix = cc.SURFACE_Y
    arm.lift_mm = 4 if fast else 3
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    arm.data = dict(schema='omi-sdk04-feedback-v1',arm='B',position_jog=True,position_10=True,
                    position_combo=True,position_once=True,position_repeat=True,wrist_jog_start=True,
                    envelope_radius_mm=node.envelope_radius_mm,envelope_anchor_mm=node.tcp_anchor,
                    jacobian=np.eye(6,7),jacobian_rows='v_m_per_rad,w_rad_per_rad')
    clock = SimpleNamespace(ns=10**9, i=0)
    clock.monotonic_ns = clock.time_ns = lambda:clock.ns
    clock.monotonic = lambda:clock.ns/1e9
    for module in (rx,cc,cc.walk,cc.fingers,cc.back,cc.jog,cc.height):
        monkeypatch.setattr(module,'time',clock)
    refs = [node.cur_joints]
    events = []
    wire = []
    device = SimpleNamespace(enabled=False,q=np.array(HOVER_1908_RAD),closed=True)
    if manual and not low:
        device.q = np.array(cc.height.CPLUS_RAD)
        if low_preset:
            # Passive hand offsets (degrees), last sample of the 14:19 lift.
            device.q += np.deg2rad([0.,-.292,-.571,.325,2.511,.019,-.801,-.714,
                .859,.019,-.318,.474,.175,.207,-.129,.204,9.122,.008,-.546,-.667])
    if orange:
        from .test_orange_trial import mock_params
        from cooking.real import orange_trial as trial
        writes = mock_params(monkeypatch,tmp_path,device)
        if arm.orange=='fruit':
            trial.air_result(tmp_path/'prior',True)
    def send(q):
        assert not isinstance(node.segment,rx.PositionHome) or node.segment.closed
        device.q = np.array(q)
        if height in ('air','air_two') and device.enabled:
            # Reproduce the measured S1 residual at A, while waiting, and at X.
            device.q[8] += np.deg2rad(.8965)
    def enable():
        if orange:
            assert writes == [] and device.gains == trial.BASE
        device.enabled = True
        device.closed = False
        events.append('A')
    def disable():
        device.enabled = False
        events.append('off')
    device.enable,device.disable = enable,disable
    device.joint_command = lambda:SimpleNamespace(publish=lambda:SimpleNamespace(
        send=send,close=lambda:setattr(device,'closed',True)))
    def publish(msg):
        clock.ns += 1
        if raising or low or (resume and clock.i<60) or msg.layout.dim[0].label.startswith((rx.cplus_control.RETURN,cc.SURFACE_Y)):
            assert not device.enabled and device.closed
        else:
            assert device.enabled
        if returning and msg.layout.dim[0].label.startswith(cc.SURFACE_Y):
            pass
        elif surface and msg.layout.dim[0].label.startswith(rx.cplus_control.SURFACE_X):
            assert not msg.data[1] and device.enabled
        elif height:
            assert msg.layout.dim[0].label.startswith(rx.cplus_control.HEIGHT)
            assert not any(msg.data[i] for i in (0,2,3,4,5))
            wire.append((clock.i,msg.data[1]))
        assert node._delta_callback(msg,manual=True)['accepted']
    arm.pub = SimpleNamespace(publish=publish)
    class End(Exception):
        pass
    def sample(timeout=.04):
        clock.i += 1
        if clock.i>(end+20 if surface else 510 if interrupt or height else 3000):
            raise End
        for _ in range(2):
            clock.ns += 5000000
            q = refs[max(0,len(refs)-8)]
            state = dict(q_deg=q,servo_cmd_deg=q,controller_cmd_deg=refs[-1],
                         rt_frame=len(refs),controller_state=dict(cur=1,cmd=1,err=0))
            node.robot.load_feedback.return_value = state
            node.ctrl_loop()
            refs.append(node.cur_joints)
        arm.data.update(state)
        arm.data.update(rx.cplus_control.feedback(node.segment))
        arm.data.update(host_ns=clock.ns,once_halves=getattr(node.segment,'halves',0),
                        reference_joint_deg=node.cur_joints,tcp_pose=fk(q),reference_tcp_pose=fk(node.cur_joints),
                        position_bootstrap=not node.position_start.confirmed)
        if height=='fruit_stale':
            arm.data['sender_callback_ns'] = clock.ns
            if node.segment.halves==2 and node.segment.closed:
                # Inject a stall after the second wrist stop and before finger descent.
                clock.ns += 31_000_000
        return np.array([fk(q),fk(node.cur_joints)])
    arm.sample = sample
    rb = cc.RB
    pad = SimpleNamespace(button_map=[rb,cc.A,cc.X,cc.Y],axes={0:1.,4:-.83},
                          cplus=True,cplus_repeat_buttons_only=True)
    # Release after one round, rearm, resume, return while waiting for X,
    # then start another set and request home again without restarting.
    taps = {10:cc.A,410:cc.X,840:cc.A,1240:cc.X,1610:cc.Y,1950:cc.A,2350:cc.X,2690:cc.Y}
    if interrupt:
        taps = {10:cc.A,410:cc.X}
    if height:
        taps = {10:cc.A}
    if low:
        # Reject low A, unsafe down, X and Y. Lift directly. A during the
        # lift must stop immediately and must not queue a preset.
        taps = {10:cc.A,25:cc.X,40:cc.Y,165:cc.A}
    if surface:
        # X during descent must stop vertical travel and never queue.
        start_x = 1740 if not (interrupt or returning) else 490
        if low_preset or orange:
            start_x = 510
        if diagonal:
            start_x = 1210
        interval = 400 if height=='fruit_resume' else 260 if fast else 380
        last_x = start_x + (rounds-1)*interval
        end = last_x + (47 if interrupt else interval+65)
        taps = {10:cc.A,start_x-30:cc.X,start_x:cc.X}
        if not interrupt:
            # A duplicate during the move is discarded. After 10 rounds, an
            # eleventh press must not trigger any finger or wrist commands.
            taps[start_x+100] = cc.X
            taps.update({start_x+i*interval:cc.X for i in range(1,rounds)})
            if prior+rounds==10:
                taps[last_x+interval-10] = cc.X
            taps[last_x+interval+5] = cc.home.LB
    if returning:
        taps.update({850:cc.Y})
        end = 1250
    if resume:
        taps = {60:cc.A,560:cc.X,910:cc.X}
        end = 1180
    if raising:
        taps = {}
        end = 100
    def poll():
        i = clock.i
        held = i>=3 and not 790<=i<830 and not (interrupt and i>=455)
        if height:
            held = 3<=i<490
            pad.axes[16] = 0.
            pad.axes[17] = 1. if 410<=i<440 else -1. if 460<=i<495 else 0.
        if low:
            held = held and not 174<=i<182
            if 150<=i<170:
                pad.axes[17] = -1.
            if 20<=i<24:
                pad.axes[17] = 1.
        if surface:
            held = 3<=i<end
            pad.axes[17] = 0. if returning and i>=810 else 1. if 410<=i<start_x-29 else -1. if i>=last_x+interval+20 and held else 0.
        if diagonal:
            # 678 down samples, then left+down. Releasing left alone must
            # never resume descent. Recenter before a fresh down and X.
            pad.axes[16] = -1. if 1088<=i<1093 else 0.
            if 1120<=i<1140:
                pad.axes[17] = 0.
        if height=='fruit_resume':
            # Keep RB held, lower after round 7, raise after round 8, no Y.
            if 245<=i-start_x<305:
                pad.axes[17] = 1.
            if 245<=i-start_x-interval<305:
                pad.axes[17] = -1.
        if resume:
            pad.axes[17] = 1. if 3<=i<34 or 480<=i<520 else -1. if 815<=i<850 else 0.
        if raising:
            pad.axes[17] = -1. if i>=5 and held else 0.
        if height=='fruit_early':
            pad.axes[17] = 1. if 340<=i<350 else 0.
        pad.button_events = []
        if held!=getattr(pad,'buttons',{}).get(rb,False):
            pad.button_events.append((rb,held,False))
        pad.buttons = {rb:held}
        if rounds>1 and start_x<=i<start_x+230:
            pad.buttons[cc.X]=True
            if i==start_x:
                pad.button_events.append((taps.pop(i),True,False))
            taps.pop(i,None)
        elif rounds>1 and i==start_x+230:
            pad.button_events.append((cc.X,False,False))
        elif i in taps:
            key = taps.pop(i)
            pad.button_events.extend([(key,True,False),(key,False,False)])
        return True
    pad.poll = poll
    def status(diag,on=False,**kwargs):
        assert device.enabled is on
    monkeypatch.setattr(cc.hand,'status',status)
    monkeypatch.setattr(cc.hand,'position',lambda s:device.q.copy())
    monkeypatch.setattr(cc.fingers,'w',SimpleNamespace(JointCommand=lambda v,*a:v))
    monkeypatch.setattr(position_home_sim,'preview',lambda *a:dict(points=20,seconds=1.,pad_min_mm=[50.]))
    def capture(task,kind):
        if kind=='passive_down':
            if task.rows:
                events.append('down')
            return
        if height=='fruit_stale':
            assert task.completed==0 and not task.orange_complete
            last = task.walk_rows[-1]
            assert last['half']==2 and last['phase']<=80
            assert last['sender_checked_ns']==last['sender_callback_ns']
            assert last['rt_frame']!=arm.data['rt_frame']
        elif orange and not raising and height!='fruit_early':
            if diagonal:
                stop = next(r for r in task.rows if r['hat_x']==-1.)
                assert stop['hat_y']==1. and stop['velocity_mm_s']==0.
            assert task.orange_complete != interrupt
            assert task.completed == prior + (0 if interrupt else rounds)
            if not interrupt:
                assert np.allclose(task.walk_rows[-1]['hand_target_rad'],cc.height.orange_profile.goal())
                if rounds==1:
                    assert np.ptp([r['tcp_pose'][1][3] for r in task.walk_rows])<.001
        if resume and kind=='manual70':
            assert task.completed==3
            assert {r['cycle'] for r in task.walk_rows}=={2,3}
        events.append(task.completed if kind=='walk' else 'height' if kind in ('height','manual70') else 'up' if kind=='raise_only' else 'Y')
        if rounds>1:
            assert task.completed==prior+rounds
            assert {r['cycle'] for r in task.walk_rows}==set(range(prior+1,prior+rounds+1))
            levels = []
            for n in range(1,rounds+1):
                cycle = [r for r in task.walk_rows if r['cycle']==n+prior]
                assert np.ptp([r['tcp_pose'][1][3] for r in cycle])<.001
                last = cycle[-1]
                levels.append(last['tcp_pose'][1][3])
                assert abs(last['wrist_mm']-5.)<.06
                assert abs(last['total_mm']-prior_mm-5.*n)<.5
                assert np.allclose(last['hand_target_rad'],task.goal)
            if height=='fruit_resume':
                assert levels[1]<levels[0]-.5 and levels[2]>levels[1]+.5
                assert abs(levels[2]-levels[3])<.001
            else:
                assert np.ptp(levels)<.001
    monkeypatch.setattr(cc,'save',capture)
    if height=='fruit_stale':
        with pytest.raises(RuntimeError,match='右臂反馈延迟过大.*回调到检查 31.000 ms'):
            cc.Control(arm,pad,device,None,None).loop()
        assert events==['A','off','height'] and not writes and not device.enabled
        assert node.segment.closed
        return
    if height=='fruit_early':
        with pytest.raises(cc.fingers.OffCenter,match='A 预摆尚未通过到位复核'):
            cc.Control(arm,pad,device,None,None).loop()
        assert events==['A','off','height'] and not wire and not writes and not device.enabled
        assert node.segment.halves==2*prior
        return
    with pytest.raises(End):
        cc.Control(arm,pad,device,None,None).loop()
    assert not taps
    if raising:
        assert events == ['up'] and writes == [] and not device.enabled
        assert 29.8 <= fk(node.cur_joints)[1][3]-origin[1,3] < 30.
        assert wire[-1][1] == 0. and node.segment.closed
        return
    if resume:
        assert events==['down','A','off','height']
        assert node.segment.halves==6 and node.segment.closed
        assert abs((node.cur_joints[1]-cc.home.JOINTS[1])*8-14.908)<.12
        assert not device.enabled and wire[0][1]<0
        assert [i for i,v in wire if v==0]==[34,520,850]
        assert any(v>0 for i,v in wire if 815<=i<850)
        return
    if returning:
        assert events==['A','off','height','Y']
        assert node.segment.done and np.allclose(node.cur_joints,cc.home.JOINTS)
        return
    if surface:
        assert events==['A','off','height']
        if diagonal:
            assert [(i,v) for i,v in wire if 1088<=i<1140]==[(1088,0.)]
            assert any(v<0 for i,v in wire if 1140<=i<1180)
        assert node.segment.closed and not device.enabled
        assert node.segment.halves==(1 if interrupt else 2*(prior+rounds))
        assert wire[-1][1]==0.
        if orange:
            assert writes == [] and device.gains == trial.BASE
            if interrupt:
                with pytest.raises(RuntimeError,match='悬空'):
                    trial.require_air()
            else:
                trial.require_air()
        if not interrupt:
            if low_preset or orange:
                assert wire[0][0]==410
                assert all(q[:2]==refs[0][:2] for q in refs[:810])
            else:
                assert min(fk(q)[1][3] for q in refs) < origin[1,3]-55.
            assert abs((node.cur_joints[1]-cc.home.JOINTS[1])*8-prior_mm-5.*rounds)<.06*rounds
            assert max(v for i,v in wire if i>last_x)==pytest.approx(.1)
        return
    if low:
        assert events==['up','up']
        assert not device.enabled and device.closed and node.segment.closed
        assert [i for i,v in wire if v==0]==[165,490]
        assert [i for i,v in wire if v>0]==[*range(151,165),*range(461,490)]
        assert all(0<=v<=.2 for i,v in wire)
        return
    if manual:
        assert min(q[0] for q in refs)<cc.home.JOINTS[0]-30/8.
    if height:
        assert events==['A','off','height']  # save() called after disable
        assert not device.enabled and device.closed and node.segment.closed
        assert wire[0][0]==410 and wire[-1]==(490,0.)
        assert all(v<0 for i,v in wire if i<440)
        assert [(i,v) for i,v in wire if 440<=i<460]==[(440,0.)]
        assert any(v>0 for i,v in wire if 460<=i<490)
        return
    if interrupt:
        assert events==['A','off',0]
        assert not device.enabled and device.closed and node.segment.closed
        assert node.segment.halves==1 and 0 < node.segment.travel < 2.5
        return
    assert events==['A','off',1,'A','off',2,'Y','A','off',1,'Y']
    assert not device.enabled and node.segment.closed
    assert node.segment.done and np.allclose(node.cur_joints,cc.home.JOINTS)


def test_fast_cli(monkeypatch):
    import sys
    stub = Mock()
    monkeypatch.setattr(cc,'session',stub)
    for action in ('check','run'):
        monkeypatch.setattr(sys,'argv',['cplus_control',action,'--speed','1.5'])
        with pytest.raises(SystemExit):
            cc.main()
        stub.assert_not_called()
        monkeypatch.setattr(sys,'argv',[*sys.argv,'--lift-mm','4'])
        cc.main()
        assert stub.call_args.kwargs == dict(lift_mm=4,fast_15=True,height_mode=False,manual_height=False)
        assert stub.call_args.args[1] is (action=='run')
        stub.reset_mock()
