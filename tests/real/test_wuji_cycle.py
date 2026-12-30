from pathlib import Path
import sys,json
import numpy as np
import pytest
from cooking.real import wuji_cycle as c
from .offline_receiver import ZStep
from cooking.real import wuji_pair as p


# SDK sample 1798525297819756547, right hand dorsal side up.
LIVE_R=np.array([[.00264988,.95136937,.30804108],
                 [.99999228,-.00341481,.00194416],
                 [.00290152,.30803355,-.95137107]])


def test_mount_axes():
    palm=LIVE_R@c.FLANGE_FROM_HAND
    assert np.allclose(-palm[:,1],[0,1,0],atol=.004)
    assert np.allclose(palm[:,0],-LIVE_R[:,1])
    assert np.allclose(-palm[:,2],LIVE_R[:,2])


def test_half_steps():
    for thumb in (False,True):
        q=np.asarray(json.loads((p.POSE).read_text())['q_rad']).reshape(20)
        r=LIVE_R
        paths=c.paths(q,r,thumb)
        model=p.Model()
        target=q.copy()
        for key in (307,308):
            path=paths[key]
            assert np.allclose(target,path[0])
            assert bool(np.any(path[:,:4]!=q[:4]))==thumb
            assert np.all(path[:,16:]==q[16:])
            for i in (1,2,3):
                sl=slice(4*i,4*i+4)
                for k in (0,15,30,50,70,85,100):
                    travel,lift=c.profile(k/100)
                    d=np.column_stack((-r[:,1],-r[:,0],-r[:,2]))@(model.fk(i,path[k,sl])-model.fk(i,path[0,sl]))
                    d+=[0,1.625*lift,2.5*travel]
                    assert np.linalg.norm(d-([0,8.*lift,5*travel] if i in c.jog.GROUP[key] else [0]*3))<.025
                dip=np.column_stack((-r[:,1],-r[:,0],-r[:,2]))@(model.fk(i,path[115,sl])-model.fk(i,path[100,sl]))
                assert np.linalg.norm(dip-[0,-2 if i in c.jog.GROUP[key] else 0,0]) < .04
            assert np.array_equal(path[100],path[-1])
            for k in range(621):
                reached=c.interpolate(target,path,min(k/470, 1.) + max(0, k-470)/400)
            assert reached
        assert np.allclose(target,q)


def test_repeat():
    w=c.Walk(True,np.eye(3))
    fb=dict(tcp_pose=np.eye(4),reference_tcp_pose=np.eye(4),envelope_anchor_mm=[0]*3,envelope_radius_mm=100)
    z=ZStep()
    for n in range(10):
        t=10+5*n
        assert w.tick(set(),set(),t,fb) is None
        key=307+n%2
        assert w.tick(set(),{615-key},t+.01,fb) is None
        w.tick(set(),set(),t+.02,fb)
        _,a=w.tick(set(),{key},t+.1,fb)
        assert z.accept(w.tag,a*1000,200,False)
        assert z.count == round(200*c.WALK_SECONDS) == 470
        previous = np.zeros(3)
        for i in range(470):
            d=z.translation()
            assert np.linalg.norm(d-previous)*200 < 5
            previous = np.asarray(d)
            travel,lift=c.profile((i+1)/470)
            if i < 141:
                assert d[2]==0
            elif i < 329:
                assert d[1]==pytest.approx(1.625)
            else:
                assert d[2]==pytest.approx(2.5)
            assert d==pytest.approx([0,1.625*lift,2.5*travel])
        fb['z_step_done']=w.tag
        assert not w.tick(set(),set(),t+2.45,fb)[1].any()
        assert w.phase==1
        assert w.finger_phase(t+2.75)==pytest.approx(1.15)
        assert w.finger_phase(t+3.05)==pytest.approx(1.3)
        w.settled=True
        w.tick(set(),set(),t+3.5,fb)
        assert w.key is None


def test_release_and_feedback():
    from cooking.real.xbox_hand_step import HandSession
    from cooking.real.gamepad_control import Mapping
    from cooking.real.xbox_step import StepSelector
    from types import SimpleNamespace as Obj
    import time
    h,s=HandSession(False,cycle=True),StepSelector()
    def tick(keys,down):
        return h.tick(s,Obj(buttons=dict.fromkeys(keys,True),axes={},
            button_events=[(k,True,False) for k in down]),Mapping(),True)[1]
    tick([],[])
    tick([311],[311])
    assert tick([311,307],[307])[2]==.0025
    assert not tick([],[]).any() and h.stop.is_set()
    h.execute=True
    for stamp,fb in [(time.monotonic(),{}),(time.monotonic()-1,{'walk_v1':True})]:
        h.feedback=stamp,fb
        with pytest.raises(RuntimeError):
            tick([311],[311])
        assert h.stop.is_set()


def test_extended_ring():
    q=np.array([.233,.0745,.016,1.104,.12895,-.03309,.62636,.50224,
                .29746,-.17766,.29621,.41766,.30514,-.25092,-.08507,.55098,
                .16,-.251,.375,.488])
    r=np.array([[.136636,.948289,.286493],[.982977,-.093929,-.157903],
                [-.122827,.303191,-.944981]])
    # Preserve the legacy hand orientation for this IK boundary case.
    r=r@np.array([[0,-1,0],[1,0,0],[0,0,1]])
    with pytest.raises(ValueError,match='无名指 S4 起点增量.*相邻点变化'):
        c.paths(q,r)
    q[14]=np.deg2rad(42)
    assert len(c.paths(q,r))==2


@pytest.mark.parametrize('source',['tcp_pose','reference_tcp_pose','missing'])
def test_walk_boundary(source):
    w=c.Walk(True,np.eye(3))
    fb=dict(tcp_pose=np.eye(4),reference_tcp_pose=np.eye(4),
            envelope_anchor_mm=[0]*3,envelope_radius_mm=100)
    if source=='missing':
        del fb['envelope_radius_mm']
    else:
        fb[source][2,3]=97.49  # only the raised corner crosses the sphere
    w.tick(set(),set(),1,fb)
    mode,a=w.tick({307},{307},2,fb)
    assert mode=='倒手未启动' and not a.any()
    assert w.key is w.tag is None and w.expected==307
    assert w.tick({307},set(),3,fb) is None


def test_independent_lift_fallback():
    q=np.zeros(20)
    q[4:16]=np.radians([10.42,-7.6,38.4,29.07,21.35,-14.77,23.78,18.5,
                         21.01,-14.62,13.76,27.88])
    r=np.array([[.14025493,.94758419,.28707624],[.98178053,-.09555817,-.1642426],
                [-.12820121,.30488169,-.94372221]])
    with pytest.raises(ValueError,match='无名指 S4 起点增量'):
        c.paths(q,LIVE_R)
    # Preserve the legacy hand orientation for the independent fallback case.
    r=r@np.array([[0,-1,0],[1,0,0],[0,0,1]])
    paths=c.paths(q,r)
    m=p.Model()
    for key,i,height in [(307,1,8),(308,2,5.3125),(308,3,5.3125)]:
        sl=slice(i*4,i*4+4)
        path=paths[key]
        delta=np.column_stack((-r[:,1],-r[:,0],-r[:,2]))@(m.fk(i,path[30,sl])-m.fk(i,path[0,sl]))
        assert delta[1]+1.625==pytest.approx(height,abs=.03)
        assert np.max(abs(path-q))<np.deg2rad(8)
        assert np.array_equal(path[100],path[-1])
    assert np.array_equal(paths[307][-1],paths[308][0])
    assert np.array_equal(paths[308][-1],q)


def test_lift_retry_and_rejection(monkeypatch):
    tried=[]
    def plan(q,r,thumb,h,key,group):
        tried.append(h)
        if key==308 and h>3.5:
            raise ValueError('S4')
        return np.zeros((131,20))
    monkeypatch.setattr(c,'_half_path',plan)
    c.paths(None,None)
    assert tried==[8,8,5.3125,4,3.5]
    def reject(*args):
        raise ValueError('S4')
    monkeypatch.setattr(c,'_half_path',reject)
    with pytest.raises(ValueError,match='各档均未通过'):
        c.paths(None,None)


def test_rejected_plan_before_enable(monkeypatch):
    from types import SimpleNamespace
    from cooking.real.xbox_hand_step import HandSession
    h=HandSession(True,cycle=True)
    h.combo=SimpleNamespace()
    h.walk=SimpleNamespace(rotation=np.eye(3))
    h.h=h.states=h.diag=None
    monkeypatch.setattr(p.hand,'status',lambda d:None)
    monkeypatch.setattr(p.hand,'position',lambda s:np.zeros(20))
    def reject(*args):
        raise ValueError('S4')
    monkeypatch.setattr(c,'paths',reject)
    h.stop.clear()
    h.run()
    assert h.stop.is_set() and not h.ready.is_set() and h.error is None


def test_readonly_ring_preview(capsys):
    q = np.zeros(20)
    q[4:16] = np.radians([10.42,-7.6,38.4,29.07,21.35,-14.77,23.78,18.5,
                          21.01,-14.62,12.9,27.88])
    original = q.copy()
    assert c.preview_ring(q, LIVE_R) is None
    assert np.array_equal(q, original)
    printout = capsys.readouterr().out
    assert '当前实测仍未通过' in printout and printout.count('假设手型') == 2


def test_preview_checks_both_groups_at_full_height(capsys):
    q = np.zeros(20)
    q[4:16] = np.radians([12.73,-7.47,37.46,28.08,22.24,-9.82,24.01,18.57,
                          21.06,-10.61,12.93,27.94])
    original = q.copy()
    with pytest.raises(ValueError, match='无名指 S4'):
        c.paths(q,LIVE_R)
    assert c.preview_ring(q,LIVE_R) is None
    assert np.array_equal(q, original)
    report = capsys.readouterr().out
    assert '中指 S3 为 28.00°，无名指 S3 为 20°' in report
    assert report.count('抬指目标 8.00 mm') == 2
    assert '不可直接串联执行' in report
    assert '13.10°' in report


@pytest.mark.parametrize('case', ['hold','release','expire','early','wrong','fresh'])
def test_late_edge(case):
    w = c.Walk(False,np.eye(3))
    w.tick(set(),set(),0,None)
    w.tick({307},{307},1,None)
    w.tick(set(),set(),3.4,None)
    pressed = set() if case == 'fresh' else {307 if case == 'wrong' else 308}
    w.tick(pressed,pressed,3.6 if case == 'early' else 4.1,None)
    held = set() if case == 'release' else pressed
    w.tick(held,set(),4.26,None)
    assert w.key is None
    if case == 'fresh':
        held = {308}
    w.tick(held,held if case == 'fresh' else set(),4.6 if case == 'expire' else 4.3,None)
    assert w.key == (308 if case in ('hold','fresh') else None)


def test_tracking_stats(capsys):
    stats = c.StepStats(307,1.)
    stats.sample(np.deg2rad([0.,-2.,0.,0.]),8)
    stats.sample(np.zeros(4),8)
    stats.report(4.25,'完成')
    msg = capsys.readouterr().out
    assert '3.250 s' in msg and '0.707°' in msg and '2.000° 中指 S2' in msg
