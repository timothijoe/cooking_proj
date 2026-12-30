import json
import time
import threading
from pathlib import Path
import sys
from types import SimpleNamespace as Obj
import numpy as np
import pytest
from cooking.real import wuji_pair as p
from cooking.real import wuji_combo as c


@pytest.mark.parametrize('fault',['release','disconnect','limit','pause','trip','r3'])
def test_combo(monkeypatch,fault):
    q=np.array(json.loads((p.POSE).read_text())['q_rad']).reshape(-1)
    initial=q.copy()
    state=Obj(t=0.,enabled=False)
    start=None
    workers=set()
    def sample():
        time.sleep(.01)
        nonlocal start
        if threading.current_thread().name=="combo-arm":
            if start is None:start=time.monotonic()-.08
            state.t=time.monotonic()-start
        else:state.t+=.01
        workers.add(threading.current_thread().name)
        if state.t>1 and fault=='limit':
            data['envelope_anchor_mm']=[30.,0.,0.]
        if fault in ('pause','trip') and state.t>1:
            mm = .425 if state.t<1.3 else (.861 if fault=='trip' else (.61 if state.t<1.6 else 0.))
            data['controller_cmd_deg'][0]=np.rad2deg(mm/1000)
        return np.stack([np.eye(4)]*2)
    cmds=[]
    msg=Obj(layout=Obj(dim=[Obj(label='xbox:flange')]))
    data=dict(envelope_anchor_mm=[0]*3,jacobian=np.eye(6,7),controller_cmd_deg=[0]*7,q_deg=[0]*7,reference_joint_deg=[0]*7,jacobian_rows='v_m_per_rad,w_rad_per_rad')
    arm=Obj(sample=sample,publish=lambda v:None,data=data,start_snapshot=np.zeros((3,3)),j2_start=np.zeros(3),
            msg=msg,pub=Obj(get_subscription_count=lambda:1,publish=lambda m:cmds.append((state.t,m.layout.dim[0].label,m.data.copy()))))
    schedule=[(.02,304,1),(.04,304,0),(.06,311,1),(.2,307,1),(.4,307,0),(2.4,308,1),(2.55,308,0),(4.6,311,0)]
    if fault=='r3':
        schedule=[(.06,311,1),(.2,318,1),(.9,318,0),(1.2,311,0)]
        a=np.deg2rad(85)
        pose=np.eye(4)
        pose[:2,:2]=[[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]]
        data.update(tcp_pose=pose,arm='B',frame='sdk_base',pose_unit='mm',calib_mode='identity')
        data['jacobian'][3:,6]=pose[:3,0]
    def poll():
        pad.button_events=[]
        if state.t>1 and fault=='disconnect':return False
        while schedule and state.t>=schedule[0][0]:
            _,k,v=schedule.pop(0)
            pad.buttons[k]=v
            pad.button_events.append((k,v,False))
        pad.axes[3]=1 if state.t>.16 and fault!='r3' else 0
        if fault=='pause' and 2.<state.t<2.2:pad.axes[3]=0
        if state.t>5:raise AssertionError('failed to stop')
        return True
    pad=Obj(buttons={},axes={},poll=poll)

    monkeypatch.setattr(p.hand,'position',lambda s:q.copy())
    monkeypatch.setattr(p.hand,'status',lambda *a:None)
    pub=Obj(send=lambda values:q.__setitem__(slice(None),[v.position for v in values]),close=lambda:None)
    h=Obj(joint_command=lambda:Obj(publish=lambda:pub),enable=lambda joints:setattr(state,'enabled',True),disable=lambda joints:setattr(state,'enabled',False))
    combo=c.Combo(fault=='r3')
    with pytest.raises(p.Released if fault in ('release','pause','r3') else RuntimeError):
        p.run(h,pad,None,None,arm,'J',1,[],combo=combo)
    assert "combo-arm" in workers and not any(t.name=="combo-arm" for t in threading.enumerate())
    assert not state.enabled and cmds[-1][2]==[0.]*6
    if fault=='r3':
        assert any(.55<=t<.9 and a[5]>0 for t,_,a in cmds)
        assert all(not any(a[:5]) and label=='xbox:base' for _,label,a in cmds)
        assert all(not any(a) for t,_,a in cmds if t>.93)
        assert np.allclose(q,initial)
        return
    assert all(label=='xbox:body' for _,label,_ in cmds)
    moving=[t for t,_,a in cmds if a[2]==.5]
    if fault=='pause':
        assert any(1<t<1.3 and np.isclose(a[2],.25) for t,_,a in cmds)
        assert any(1.3<=t<1.33 and not any(a) for t,_,a in cmds)
        assert all(not any(a) for t,_,a in cmds if 1.3<=t<2.2)
        assert moving[-1]>4.4 and combo.used=={307:1,308:1}
        return
    if fault=='trip':
        assert 1.3<=state.t<1.35
        return
    assert moving and max(np.diff(moving))<.12
    if fault=='release':
        assert moving[-1]>4.4 and combo.used=={307:1,308:1}
        model=p.Model()
        for i in [1,2,3]:
            sl=slice(4*i,4*i+4)
            assert np.allclose(model.fk(i,q[sl])-model.fk(i,initial[sl]),[0,0,5],atol=.025)
    else:assert np.allclose(q[8:16],initial[8:16])

@pytest.mark.parametrize('persistent',[False,True])
def test_release_settling(monkeypatch,persistent):
    arm=Obj(n=0,data=dict(jacobian=np.zeros((6,7)),controller_cmd_deg=[0.]*7,
        q_deg=[0.]*7,reference_joint_deg=[0.]*7,jacobian_rows='v_m_per_rad,w_rad_per_rad'))
    def sample(timeout):
        arm.n+=1
        arm.data['q_deg'][0]=-.20123 if persistent or arm.n==20 else 0.
        return np.stack([np.eye(4)]*2)
    arm.sample=sample
    monkeypatch.setattr(p,'clock',lambda:arm.n*.01)
    if persistent:
        with pytest.raises(SystemExit,match='J1'):
            p.preflight(arm,settling=True)
        assert arm.n==300
    else:
        p.preflight(arm,settling=True)
        assert arm.n==120


def test_level_hold():
    def feedback(deg,dx=0.):
        a=np.deg2rad(90-deg)
        t=np.eye(4)
        t[0,3]=dx
        t[:2,:2]=[[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]]
        j=np.zeros((6,7))
        j[3:,6]=t[:3,0]
        return dict(tcp_pose=t,jacobian=j,arm='B',calib_mode='identity',
                    frame='sdk_base',pose_unit='mm',jacobian_rows='v_m_per_rad,w_rad_per_rad')
    for sign in (1,-1):
        task=c.LevelHold()
        assert not any(task.command(feedback(sign*5),0))
        assert np.allclose(task.command(feedback(sign*5),.4),[0]*5+[sign*.05])
        assert not any(task.command(feedback(.1),.6))
        assert not any(task.command(feedback(2),.8))
    for end,dt,dx in [(9,.5,0),(179,.5,0),(5,2.1,0),(5,.5,1),(5.3,.5,0)]:
        task=c.LevelHold()
        task.command(feedback(5),0)
        with pytest.raises(RuntimeError):
            task.command(feedback(end,dx),dt)


def test_cycle_crosses_90_seconds(monkeypatch):
    clock = Obj(t=0.)
    stop = threading.Event()
    combo = c.Combo()
    combo.cycle = True
    combo.walk = Obj(key=None, phase=0., settled=False, stats=None, started=89.)
    combo.walk.finger_phase = lambda now: combo.walk.phase
    def advance(dt):
        clock.t += dt
        if clock.t >= 89:
            combo.walk.key = 307
            combo.walk.phase = min(1., (clock.t-89)/3)
        if clock.t >= 95:
            stop.set()
    monkeypatch.setattr(c,'time',Obj(monotonic=lambda:clock.t,sleep=advance))
    monkeypatch.setattr(c.hand,'status',lambda *args:None)
    q = np.zeros(20)
    monkeypatch.setattr(c.hand,'position',lambda _:q.copy())
    sent = []
    path = np.zeros((101,20))
    path[:,4] = np.linspace(0,.01,101)
    combo._fingers(None,{307:path},q,None,None,lambda:({311},set()),
                   lambda target:sent.append((clock.t,target[4])),None,None,stop)
    assert sent[-1][0] > 94 and combo.walk.settled
    assert sent[-1][1] == pytest.approx(.01) and combo.used[307] == 1
