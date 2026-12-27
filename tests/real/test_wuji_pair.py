import sys,json
from pathlib import Path
from types import SimpleNamespace as Obj
import pytest
import numpy as np
from cooking.real import wuji_pair as p

@pytest.mark.parametrize('mode,sign,fault',[('A',-1,'single'),('A',1,''),('B',-1,''),('B',1,'release'),('A',1,'reverse'),('A',-1,'timeout')])
def test_pair(monkeypatch,mode,sign,fault):
    q=np.array(json.loads((p.POSE).read_text())['q_rad']).reshape(-1)
    state=Obj(t=0.,z=0.,v=0.,enabled=False)
    def sample():
        state.t+=.01
        if state.t>.6 and fault=='timeout':raise RuntimeError('timeout')
        state.z+=state.v*.01*(-1 if fault=='reverse' else 1)
        a=np.stack([np.eye(4)]*2)
        a[:,2,3]=state.z
        return a
    keys=[(.12,307),(10. if mode=='A' else 9.,308)]
    def controls(pad):
        if not pad.first:
            pad.first=True
            return set(),set()
        if state.t>.6 and fault=='release':return set(),set()
        return {p.RB},({keys.pop(0)[1]} if keys and state.t>=keys[0][0] else set())
    monkeypatch.setattr(p,'clock',lambda:state.t)
    monkeypatch.setattr(p,'time',Obj(time=lambda:state.t,sleep=lambda n:None))
    monkeypatch.setattr(p.hand,'controls',controls)
    monkeypatch.setattr(p.hand,'position',lambda s:q.copy())
    monkeypatch.setattr(p.hand,'wait_for_rb',lambda *a:q.copy())
    monkeypatch.setattr(p.hand,'status',lambda *a:None)
    pub=Obj(send=lambda cmds:q.__setitem__(slice(None),[c.position for c in cmds]),close=lambda:None)
    h=Obj(joint_command=lambda:Obj(publish=lambda:pub),enable=lambda joints:setattr(state,'enabled',True),disable=lambda joints:setattr(state,'enabled',False))
    arm=Obj(sample=sample,publish=lambda v:setattr(state,'v',v))
    log=[]
    def run():p.run(h,Obj(first=False,rb_released=False),None,None,arm,mode,sign,log,1 if fault=='single' else 2)
    if fault=='single':
        run()
        assert abs(state.z*sign-10)<.03 and all(r[1]==0 for r in log)
    elif fault:
        with pytest.raises(p.Released if fault=='release' else RuntimeError,match={'release':None,'reverse':'方向','timeout':'timeout'}[fault]):run()
        assert len(log)>10
    else:
        run()
        assert abs(state.z*sign-(20 if mode=='A' else 10))<.03
    assert state.v==0 and not state.enabled

def test_impedance_lag():
    assert p.speed(5.,.1,.1)==.7
    assert 0<p.speed(5.,.5,0.)<.7
    assert p.speed(5.,1.2975,.4485)==0
    base=np.stack([np.eye(4)]*2)
    now=base.copy()
    now[:,2,3]=[.4485,1.30]
    with pytest.raises(RuntimeError,match='0.85'):
        p.displacements(base,now,1)
def test_receiver_restart_cannot_hide_offset():
    data=dict(jacobian=np.eye(6,7),jacobian_rows='v_m_per_rad,w_rad_per_rad',
              controller_cmd_deg=[np.degrees(.00071)]+[0.]*6,q_deg=[0.]*7)
    data['reference_joint_deg']=[0.]*7
    arm=Obj(data=data,sample=lambda timeout:np.stack([np.eye(4)]*2))
    assert p.controller_error(data)==pytest.approx(.71)
    with pytest.raises(SystemExit):p.preflight(arm)

def test_offset_drift():
    base=np.array([.5,0,0])
    assert p.tracking(base,base)==0
    with pytest.raises(RuntimeError,match='新增'):p.tracking(-base,base)
    with pytest.raises(RuntimeError,match='绝对'):p.tracking(base*20,base)

def test_stable_bias_and_limits():
    m=np.stack([np.eye(4)]*2)
    data=dict(jacobian=np.eye(6,7),jacobian_rows='v_m_per_rad,w_rad_per_rad',q_deg=[0.]*7)
    arm=Obj(data=data,sample=lambda timeout:m)
    for mm in (1.1,10.):
        m[1,0,3]=mm
        data['controller_cmd_deg']=data['reference_joint_deg']=[np.degrees(mm/1000)]+[0.]*6
        if mm==1.1:p.preflight(arm)
        else:
            with pytest.raises(SystemExit):p.preflight(arm)

def test_pair_progress():
    monitor=p.Progress(0.,0.)
    monitor.check(1.5,.09,.70,5.)
    with pytest.raises(p.TrialStop,match='停滞'):monitor.check(3.,.11,.75,5.)
    p.Progress(0.,4.94).check(1.5,4.95,4.98,5.)

@pytest.mark.parametrize('button',[307,308])
def test_extra_button_stops(button):
    with pytest.raises(p.TrialStop,match='X 尚未完成'):p.key_check(0,{button},True)

def test_follow_hysteresis():
    f=p.Follow()
    assert f.command(0,5,.781,.132,.649)==pytest.approx(.3)
    assert f.command(.01,5,.781,.132,.68)==0
    assert f.command(.2,5,.781,.2,.58)==0
    assert f.command(.4,5,.781,.4,.40)>0
    assert f.command(.5,5,1.,.3,.7)==0
    with pytest.raises(p.TrialStop):f.command(1.51,5,1.,.3,.7)

@pytest.mark.parametrize('tau',[.03,.8,1.1,None])
def test_follow_plant(tau):
    f=p.Follow()
    ref=actual=0.
    endpoint=None
    for i in range(1300):
        try:v=f.command(i*.01,5.,ref,actual,abs(ref-actual))
        except p.TrialStop:
            assert tau is None and ref<.66
            return
        if endpoint is None and ref>=4.975:endpoint=i
        assert i<1100 or (endpoint is not None and endpoint<1100 and i-endpoint<200 and v==0.)
        assert 0<=v<=.7 and abs(ref-actual)<.85
        ref+=v*.01
        if tau:actual+=(ref-actual)*.01/tau
        if ref>=4.975 and abs(actual-5)<.18:
            assert tau is not None
            return
    pytest.fail(f'tau={tau}, ref={ref}, actual={actual}')

def test_endpoint_stability():
    e=p.Endpoint()
    for t,a in [(0,4.74),(.1,4.751),(.4,4.795),(.6,4.798)]:
        assert not e.check(t,a,4.976,5,.01,True)
    assert e.check(.8,4.799,4.976,5,.01,True)
    assert not e.check(.9,4.79,4.976,5,.018,True)
    assert not e.check(1.,4.79,4.976,5,.01,False)

def test_travel():
    m=np.stack([np.eye(4)]*2)
    assert p.travel(m,dict(envelope_anchor_mm=[0,0,0]),-1)==10
    with pytest.raises(RuntimeError):p.travel(m,dict(envelope_anchor_mm=[0,0,6]),-1,10.)
    with pytest.raises(RuntimeError):p.travel(m,{},-1)

def test_soft_start():
    f=p.Follow(soft=True)
    assert f.command(0,10,0,0,0)==.15
    assert f.command(.5,10,.2,.1,.1)==pytest.approx(.825)
    assert f.command(2.,10,.77,.154,.616)==.12
    assert f.command(3.,10,.89,.24,.652)==0
    assert f.command(3.5,10,.89,.51,.40)==.15
    m=np.stack([np.eye(4)]*2)
    data=dict(envelope_anchor_mm=[0,0,1.476])
    assert p.travel(m,data,-1,10,1)==pytest.approx(11.476)
    with pytest.raises(RuntimeError):p.travel(m,data,-1,10,2)

def test_a_lead_and_3d_pause():
    f=p.Follow(soft=True)
    f.command(0,10,0,0,0)
    assert f.command(2,10,1.,1.,0.)==1.5
    assert f.command(3,10,1.53,1.37,.404)<.8
    assert f.command(4,10,1.828,2.07,.625)==.12
    assert f.command(4.1,10,1.845,2.1,.651)==0
    with pytest.raises(p.TrialStop,match='三维新增'):
        f.command(5.13,10,1.845,2.206,.668)

def test_synced_xy():
    q=np.array(json.loads((p.POSE).read_text())['q_rad'])
    plan=p.Plan(q,'A')
    for stage,expected in [(0,[5,0,0]),(1,[5,5,5])]:
        result=p.synced_target(plan,stage,10,10*stage+9.8,10*stage+9.98,0,True,False).reshape(5,4)
        tips=[plan.m.fk(i,result[i])[2]-plan.m.fk(i,plan.q[i])[2] for i in (1,2,3)]
        assert np.allclose(tips,expected,atol=.025)
        assert np.array_equal(result[[0,4]],plan.q[[0,4]])
        assert p.synced_target(plan,stage,10,0,0,0,False,True) is None

def test_j2_offset_report():
    cmd=[0.,-65.38504,0.,0.,0.,0.,0.]
    data=dict(jacobian=np.eye(6,7),jacobian_rows='v_m_per_rad,w_rad_per_rad',
              controller_cmd_deg=cmd,reference_joint_deg=cmd,q_deg=[0.,-65.19959,0.,0.,0.,0.,0.])
    m=np.stack([np.eye(4)]*2)
    m[1,:3,3]=p.controller_offset(data)
    arm=Obj(data=data,sample=lambda timeout:m)
    p.preflight(arm)
    data['q_deg'][1]=cmd[1]+.20
    with pytest.raises(RuntimeError,match='J2 '):p.start_sample(m,data)
    data['q_deg'][1]=cmd[1]
    data['q_deg'][2]=.151
    with pytest.raises(RuntimeError,match='J3 '):p.start_sample(m,data)
