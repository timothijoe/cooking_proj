import sys,json
from pathlib import Path
from types import SimpleNamespace as Obj
import pytest
import numpy as np
from cooking.real import wuji_pair as p

def test_edges():
    e=p.jog.Edges()
    e.read(set(),set(),False)
    assert e.read({307},{307},False)==307
    assert e.read({307},set(),False) is None
    assert e.read({308},{308},True) is None
    assert e.read({308},set(),False) is None
    with pytest.raises(RuntimeError):e.read({307,308},{307,308},False)

@pytest.mark.parametrize('stop',[.6,4.,18.])
def test_independent(monkeypatch,stop):
    q=np.array(json.loads((p.POSE).read_text())['q_rad']).reshape(-1)
    initial=q.copy()
    state=Obj(t=0.,z=0.,v=0.,enabled=False)
    def sample():
        state.t+=.01
        state.z+=state.v*.01
        a=np.stack([np.eye(4)]*2)
        a[:,:3,:3]=[[0,0,1],[1,0,0],[0,1,0]]
        a[:,2,3]=state.z
        return a
    keys=[(.12,308),(3.,304),(14.,307)]
    def controls(pad):
        if not pad.first:
            pad.first=True
            return set(),set()
        if state.t>stop:return set(),set()
        return {p.RB},({keys.pop(0)[1]} if keys and state.t>=keys[0][0] else set())
    monkeypatch.setattr(p,'clock',lambda:state.t)
    monkeypatch.setattr(p,'time',Obj(time=lambda:state.t,sleep=lambda n:None))
    monkeypatch.setattr(p.hand,'controls',controls)
    monkeypatch.setattr(p.hand,'position',lambda s:q.copy())
    monkeypatch.setattr(p.hand,'wait_for_rb',lambda *a:q.copy())
    monkeypatch.setattr(p.hand,'status',lambda *a:None)
    pub=Obj(send=lambda cmds:q.__setitem__(slice(None),[c.position for c in cmds]),close=lambda:None)
    h=Obj(joint_command=lambda:Obj(publish=lambda:pub),enable=lambda joints:setattr(state,'enabled',True),disable=lambda joints:setattr(state,'enabled',False))
    data=dict(envelope_anchor_mm=[0]*3,jacobian=np.eye(6,7),controller_cmd_deg=[0]*7,q_deg=[0]*7,reference_joint_deg=[0]*7,jacobian_rows='v_m_per_rad,w_rad_per_rad')
    arm=Obj(sample=sample,publish=lambda v:setattr(state,'v',v),data=data,start_snapshot=np.zeros((3,3)),j2_start=np.zeros(3))
    log=[]
    with pytest.raises(p.Released):
        p.run(h,Obj(first=False,rb_released=False),None,None,arm,'J',1,log)
    assert not state.enabled and state.v==0
    prev=initial
    for t,key,a,b,actual,target,added,v in log:
        if key!=304:assert v==0
        if key!=307:assert np.array_equal(prev[4:8],target[4:8])
        if key!=308:assert np.array_equal(prev[8:16],target[8:16])
        prev=target
    if stop==18:
        assert abs(state.z-10)<.04
        assert np.allclose(arm.jog_trace[-1]["actual_in_body_mm"],[0,-10,0],atol=.04)
        assert np.array_equal(arm.jog_vector,[0,0,1])
        model=p.Model()
        for i in (1,2,3):
            sl=slice(i*4,i*4+4)
            assert np.allclose(model.fk(i,q[sl])-model.fk(i,initial[sl]),[0,0,5],atol=.025)

def test_pause_requires_fresh_a(monkeypatch):
    state=Obj(t=0.,v=0.)
    q=np.zeros(20)
    base=np.stack([np.eye(4)]*2)
    keys=[.1,1.4,2.5]
    def poll():
        if state.t>=3:raise p.Released()
        return {p.RB},({304} if keys and state.t>=keys[0] and keys.pop(0) else set())
    def sample():
        state.t+=.01
        m=base.copy()
        if state.t>.5:
            m[1,2,3]=.7
            m[0,2,3]=.04 if state.t<2 else .6
        return m
    monkeypatch.setattr(p,'clock',lambda:state.t)
    monkeypatch.setattr(p,'time',Obj(time=lambda:state.t,sleep=lambda n:None))
    monkeypatch.setattr(p.hand,'position',lambda s:q.copy())
    monkeypatch.setattr(p.hand,'status',lambda *a:None)
    arm=Obj(sample=sample,publish=lambda v:None,data=dict(envelope_anchor_mm=[0]*3))
    log=[]
    with pytest.raises(p.Released):
        p.jog_loop(None,{},q,base,None,1,arm,None,None,poll,lambda q:None,log)
    assert all(r[-1]==0 for r in log if .51<r[0]<2.5)
    assert any(r[-1]>0 for r in log if r[0]>2.51)

def test_no_minimum_feed():
    f=p.JogFollow()
    f.command(0,10,0,0,0)
    assert f.command(2,10,2.268,1.689,.641)==0
    assert 0<f.command(3,10,2.22,1.66,.611)<.04
    assert f.command(4,10,2.268,1.67,.651)==0
    assert f.paused==4

@pytest.mark.parametrize('tau',[.1,.8,1.4,2.])
def test_lagged_wrist(tau):
    f=p.JogFollow()
    progress=p.Progress(0,0)
    finish=p.Endpoint()
    endpoint=None
    a=b=0.
    for i in range(6000):
        t=i*.01
        progress.check(t,a,b,10)
        v=f.command(t,10,b,a,1.08*abs(b-a))
        assert f.paused is None and 0<=v<=1.5
        b+=.01*v
        a+=(b-a)*.01/tau
        assert b<=10
        if 10-b<=.025 and endpoint is None:endpoint=t
        if endpoint is not None:assert t-endpoint<6
        if finish.check(t,a,b,10,0,endpoint is not None):break
    else:pytest.fail("未稳定到位")
    assert b>=9.975 and a>9.75
    print(tau,t,a,b)

@pytest.mark.parametrize('label',['+X','-X','+Y','-Y','+Z','-Z'])
def test_rotated_flange(label):
    idx,sign='XYZ'.index(label[1]),(1 if label[0]=='+' else -1)
    m=np.stack([np.eye(4)]*2)
    m[0,:3,:3]=np.array([[0,0,1],[1,0,0],[0,1,0]])
    v=m[0,:3,idx]
    end=m.copy()
    end[:,:3,3]+=10*sign*v
    assert p.displacements(m,end,sign,10,idx)==(10.,10.)
    assert p.travel(m,dict(envelope_anchor_mm=[0]*3),sign,10,2,v)==20
    sent=[]
    arm=Obj(jog_axis=idx,msg=Obj(layout=Obj(dim=[Obj()])),pub=Obj(publish=lambda x:sent.append(x.data)))
    p.Arm.publish(arm,0)
    assert sent[-1]==[0]*6 and arm.msg.layout.dim[0].label=='xbox:base'
    with pytest.raises(RuntimeError):p.Arm.publish(arm,sign)
    arm.jog_vector=v
    p.Arm.publish(arm,sign)
    assert sent[-1]==(sign*v/10).tolist()+[0]*3
    end[:,:3,3]+=m[0,:3,(idx+1)%3]
    with pytest.raises(RuntimeError,match='横向'):p.displacements(m,end,sign,10,idx)

@pytest.mark.parametrize('axial,side',[(.19,.55),(.39,.1),(-.1,.35),(.61,.1),(.64,0),(.66,0)])
def test_directional_budget(axial,side):
    f=p.JogFollow()
    added=np.hypot(axial,side)
    for i in range(150):
        v=f.command(i*.01,10,4,4-axial,added,axial)
        if f.paused is not None:
            assert added>=.65 and v==0
            break
    if added>=.63:
        assert v==0
    else:
        assert np.hypot(abs(axial)+.32*v,side)<=.630001
        assert added+.24*v<=.630001
        assert v>(.63-added)/.60

@pytest.mark.parametrize('tau',[.1,.8,1.4,2.])
def test_jog_time_with_side_error(tau):
    def simulate(directional):
        f=p.JogFollow()
        a=b=0.
        for i in range(9000):
            side=.55*(min(1.,a/10)**.7)
            v=f.command(i*.01,10,b,a,np.hypot(b-a,side),b-a if directional else None)
            assert f.paused is None and 0<=v<=1.5
            b+=v*.01
            a+=(b-a)*.01/tau
            if 10-b<=.025 and 10-a<.25:return i*.01
        raise AssertionError('timeout')
    old,new=simulate(False),simulate(True)
    print(tau,old,new)
    assert new<old

@pytest.mark.parametrize('sequence',[(305,304),(304,305),(305,305)])
def test_wrist_steps(monkeypatch,sequence):
    state=Obj(t=0.,v=0.,z=0.)
    q=np.zeros(20)
    base=np.stack([np.eye(4)]*2)
    keys=[(.1,sequence[0]),(14.,sequence[1])]
    def poll():
        if state.t>=28:raise p.Released()
        return {p.RB},({keys.pop(0)[1]} if keys and state.t>=keys[0][0] else set())
    def sample():
        state.t+=.01
        state.z+=state.v*.01
        m=base.copy()
        m[:,2,3]=state.z
        return m
    monkeypatch.setattr(p,'clock',lambda:state.t)
    monkeypatch.setattr(p,'time',Obj(time=lambda:state.t,sleep=lambda n:None))
    monkeypatch.setattr(p.hand,'position',lambda s:q.copy())
    monkeypatch.setattr(p.hand,'status',lambda *a:None)
    arm=Obj(sample=sample,publish=lambda v:setattr(state,'v',v),data=dict(envelope_anchor_mm=[0]*3))
    log=[]
    with pytest.raises(p.Released):
        p.jog_loop(None,{},q,base,None,1,arm,None,None,poll,lambda q:None,log)
    for n,key in enumerate(sequence):
        rows=[r for r in log if r[1]==key and int(r[0]>=14)==n]
        assert abs(rows[-1][2]-10)<.04
        assert all(r[7]*(1 if key==304 else -1)>=0 and not any(r[5]) for r in rows)
    assert abs(state.z-sum(10 if k==304 else -10 for k in sequence))<.08
