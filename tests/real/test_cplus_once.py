"""No ROS/SDK connections. Run the real A/X trial and dedicated receiver against delayed feedback."""
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real import cplus_once as once, fingers_only as f, omi_wrist_jog as jog
from cooking.real.poses import right_standard, cplus
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import CplusSegment, ONCE_LABEL, LIVE_LABEL, CM_LABEL, REPEAT_LABEL


def test_feedback_age_boundary_and_rejected_frame_details():
    previous = dict(rt_frame=691893, host_ns=1798705660613363714)
    # Synthetic next sample after the last successful potato frame.
    stamp = previous['host_ns'] + 10_000_000
    fb = dict(rt_frame=691903, host_ns=stamp, sender_callback_ns=stamp+8_000_000)
    once.check_feedback_age(fb, stamp, None, 'test')
    once.check_feedback_age(fb, stamp+29_999_999, previous, 'test')
    with pytest.raises(RuntimeError,match='帧 691903.*30.000 ms.*8.000 ms.*22.000 ms.*691893.*10.000 ms'):
        once.check_feedback_age(fb, stamp+30_000_000, previous, '右臂反馈延迟过大')
    with pytest.raises(RuntimeError,match='腕部反馈过期'):
        once.check_feedback_age(fb, stamp-1, None, '腕部反馈过期')
    fb.update(dds_source_ns=stamp+1_000_000, dds_received_ns=stamp+1_100_000)
    with pytest.raises(RuntimeError,match='打戳到发布 1.000 ms，DDS 传递 0.100 ms，接收到回调 6.900 ms'):
        once.check_feedback_age(fb, stamp+30_000_000, previous, '右臂反馈延迟过大')


def test_one_receiver_budget():
    r = CplusSegment()
    r.set_live_anchor(np.eye(4))
    data = [0.,0.,-.015,0.,0.,0.]
    for label in (CM_LABEL,LIVE_LABEL,REPEAT_LABEL):
        assert not r.accept(label+'1:2',data,2)
    assert not r.accept(ONCE_LABEL+'1:2',[0.,0.,.015,0.,0.,0.],2)
    assert r.accept(ONCE_LABEL+'1:2',data,2)
    r.delta([0.]*3,[0.]*3,1,.15,3)
    r.travel=2.499
    assert r.delta([0.,0.,-2.499],[0.,0.,-2.499],2,7.,4)[2]==pytest.approx(-.001)
    assert r.accept(ONCE_LABEL+'1:5',[0.]*6,5)
    assert r.accept(ONCE_LABEL+'6:6',data,6)
    r.travel=2.5
    assert r.accept(ONCE_LABEL+'6:7',[0.]*6,7)
    assert not r.accept(ONCE_LABEL+'8:8',data,8)


@pytest.mark.parametrize('fault',['ok','slow','ik_rounding','release','early','again','stale','stall','hand',
                                  'repeat','repeat_hold','repeat_release','repeat_early','repeat_stall'])
def test_coupled_trial(monkeypatch,fault):
    pose = np.array(right_standard()['tcp_pose'])
    axis = -jog.forward(pose)
    repeat = fault.startswith("repeat")
    receiver = CplusSegment(repeat=repeat)
    receiver.set_live_anchor(pose)
    clock = SimpleNamespace(ns=1000000000)
    clock.monotonic_ns = clock.time_ns = lambda: clock.ns
    clock.monotonic = lambda: clock.ns/1e9
    for mod in (once,jog,f):
        monkeypatch.setattr(mod,'time',clock)
    arm = jog.RightArm.__new__(jog.RightArm)
    arm.position_repeat = repeat
    arm.position_jog = arm.position_10 = arm.position_once = True
    arm.msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace()]))
    arm.data = dict(schema='omi-sdk04-feedback-v1',arm='B',position_jog=True,position_10=True,
                    position_once=True,position_repeat=repeat,wrist_jog_start=True,envelope_radius_mm=52. if repeat else 21.,
                    envelope_anchor_mm=pose[:3,3].tolist(),jacobian=np.eye(6,7),
                    jacobian_rows='v_m_per_rad,w_rad_per_rad')
    refs = [pose[:3,3].copy()]
    run = SimpleNamespace(i=0,speed=0.)
    sent, events, wire = [],[],[]
    def pub(msg):
        # An emergency zero can share the fake clock tick with the previous zero.
        clock.ns+=1
        assert receiver.accept(msg.layout.dim[0].label,msg.data,clock.ns)
        run.speed = np.linalg.norm(msg.data)*10.
        wire.append((run.i,run.speed))
    arm.pub = SimpleNamespace(publish=pub)
    def measured():
        if fault=='stall':
            return refs[0]
        return refs[max(0,len(refs)-(14 if fault=='slow' else 12))]
    def sample(timeout=.04):
        run.i+=1
        for _ in range(2):
            ref,q = refs[-1],measured()
            target = ref
            if run.speed:
                v = receiver.delta(ref,q,len(refs),run.speed,clock.ns)
                if v is not None and receiver.allowed(ref,q,ref+v,clock.ns):
                    target = ref+np.asarray(v)*(.999 if fault=='ik_rounding' else 1.)
                    receiver.travel += np.linalg.norm(v)
            refs.append(target)
            clock.ns+=5000000
        def joint(x):
            return np.r_[np.rad2deg((x-refs[0])/1000.),np.zeros(4)]
        out=np.stack([pose,pose])
        out[:,:3,3]=[measured(),refs[-1]]
        arm.data.update(host_ns=clock.ns-(50000000 if fault=='stale' and run.i==450 else 0),
                        once_halves=receiver.halves,q_deg=joint(measured()),rt_frame=len(refs),
                        controller_cmd_deg=joint(refs[-1]),reference_joint_deg=joint(refs[-1]))
        return out
    arm.sample = sample
    task = once.Single(arm,sample())
    angles = np.array(cplus.HOVER_1908_RAD)
    def buttons(pad):
        i=run.i
        if i==2 or (fault=='release' and i==450):
            return set(),set()
        if fault=='repeat_release' and i==825:
            return set(),set()
        if fault in ('repeat_hold','repeat_early') and i==765:
            return set(),set()
        if fault=='repeat_hold' and 390<i<745:
            return {f.RB,once.X},set()
        if fault=='repeat_early' and i==560:
            return {f.RB,once.X},{once.X}
        if fault in ("repeat","repeat_release") and i in range(750,3901,360):
            return {f.RB,once.X},{once.X}
        if i==3:
            return {f.RB},{f.RB}
        if i==15:
            return {f.RB,304},{304}
        if i==390 or (fault=='early' and i==60) or (fault=='again' and i==450):
            return {f.RB,once.X},{once.X}
        return {f.RB},set()
    def position(_):
        out = sent[-1].copy() if sent else angles.copy()
        if fault=='repeat_stall' and run.i>=405:
            out[4]+=.019
        if fault=='hand' and run.i==450:
            out[7]+=.05
        return out
    # Exercise the actual axis/button filtering throughout A, X and both
    # half-steps, including the drift observed during the second exchange.
    pad = SimpleNamespace(rb_released=False, button_map=[f.RB,*f.KEYS,f.PRESET_KEY],
                          cplus_repeat_buttons_only=repeat)
    def poll_pad():
        held, down = buttons(pad)
        pad.buttons = {key: True for key in held}
        pad.button_events = [(key, True, False) for key in down]
        pad.axes = {2:-1.,5:-1.}
        if repeat:
            pad.axes.update({0:1.,1:-1.,3:-.274,4:1. if run.i%2 else -1.})
        return True
    pad.poll = poll_pad
    monkeypatch.setattr(f.hand,'status',lambda *a,**kw:None)
    monkeypatch.setattr(f.hand,'position',position)
    monkeypatch.setattr(f,'w',SimpleNamespace(JointCommand=lambda v,*a:v))
    handpub = SimpleNamespace(send=lambda target:sent.append(np.array(target)),close=lambda:None)
    hand = SimpleNamespace(joint_command=lambda:SimpleNamespace(publish=lambda:handpub),
                           enable=lambda:events.append('on'), disable=lambda:events.append('off'))
    def trial():
        f.trial(hand,None,None,pad,task,cplus=True,quick=True,
                checked=angles,one_x=True,coupled=task)
    if fault=='repeat_stall':
        with pytest.raises(RuntimeError,match='抬指未到位'):
            trial()
        assert not wire
    elif repeat:
        trial()
        if fault=='repeat':
            assert receiver.halves==20 and task.completed==10
            assert task.offset==pytest.approx(50.,abs=.30)
            assert all(r['cycle']==1 for r in task.rows if r['rt_frame']<1499)
            steps = np.diff(np.array([r['hand_target_rad'] for r in task.rows]),axis=0)
            assert 23. < np.degrees(abs(steps).max())*100 < 27.001
        elif fault=='repeat_release':
            assert receiver.halves==3 and task.completed==1
        else:
            assert receiver.halves==2 and task.completed==1
    elif fault in ('ok','slow','ik_rounding'):
        trial()
        assert receiver.halves == 2 and task.task.cycles == 1
        assert (measured()-refs[0])@axis == pytest.approx(5.,abs=.045)
        np.testing.assert_allclose(sent[-1],cplus.CPLUS_RAD,atol=1e-10)
    else:
        with pytest.raises(RuntimeError, match='右臂反馈延迟过大.*50.000 ms' if fault=='stale' else None):
            trial()
        assert receiver.halves == (0 if fault=='early' else 1)
    assert events==['on','off']
    assert receiver.closed and run.speed==0.
    assert np.abs(np.diff(sent,axis=0)).max() <= .00480001
    assert all(i>390 and 0<=v<=7.331 for i,v in wire)


def test_repeat_receiver_limit():
    r=CplusSegment(repeat=True)
    r.set_live_anchor(np.eye(4))
    data=[0.,0.,-.015,0.,0.,0.]
    assert not r.accept(ONCE_LABEL+'1:2',data,2)
    for i in range(20):
        tag=3*i+1
        assert r.accept(REPEAT_LABEL+f'{tag}:{tag}',data,tag)
        r.travel=2.49
        assert r.accept(REPEAT_LABEL+f'{tag}:{tag+1}',[0.]*6,tag+1)
    assert not r.accept(REPEAT_LABEL+'61:62',data,62)
    with pytest.raises(RuntimeError):
        r.check_line([0.,0.,-50.2])


def test_repeat_sticks_dont_trigger_or_mask_rb_release():
    pad = SimpleNamespace(poll=lambda:True,button_map=[f.RB,*f.KEYS,f.PRESET_KEY],
                          cplus=True,cplus_repeat_buttons_only=True,
                          axes={0:1.,1:-1.,2:-1.,3:-.274,4:-1.,5:-1.},
                          buttons={f.RB:True},button_events=[])
    assert f.guarded(pad) == (set(),set())
    assert pad.axes[3] == -.274
    for code in (2,5,16,17):
        pad.axes[code]=1.
        with pytest.raises(f.OffCenter):
            f.guarded(pad)
        pad.axes[code]=-1. if code in (2,5) else 0.
    pad.button_events=[(f.RB, False, False),(f.RB, True, False)]
    with pytest.raises(f.ReleasedRB):
        f.guarded(pad)
    pad.button_events=[]
    pad.buttons={}
    with pytest.raises(f.ReleasedRB):
        f.guarded(pad)
    pad.poll=lambda:False
    with pytest.raises(RuntimeError,match='断开'):
        f.guarded(pad)
