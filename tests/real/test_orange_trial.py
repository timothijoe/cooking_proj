"""No SDK import, network, devices or real recordings."""
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real import orange_trial as trial, cplus_control as cc, orange_profile


def mock_params(monkeypatch,tmp_path,device):
    writes = []
    monkeypatch.setattr(trial,'w',SimpleNamespace(ControlMode=SimpleNamespace(Mit=1)))
    monkeypatch.setattr(trial,'recording',lambda name:tmp_path/name)
    monkeypatch.setattr(trial,'require_hardware',lambda:None)
    device.serial_number = trial.hand.SN
    device.control_mode = lambda:SimpleNamespace(get=lambda:1)
    device.effort_limit = lambda:SimpleNamespace(get=lambda:[1.]*20)
    device.gains = list(trial.BASE)
    def write(values):
        assert not device.enabled
        writes.append(values)
        device.gains = list(values)
    device.mit_params = lambda:SimpleNamespace(set=write,get=lambda:[
        SimpleNamespace(kp=kp,kd=kd) for kp,kd in device.gains])
    return writes


@pytest.mark.parametrize('failure',['changed','mode','enabled','unconfirmed','no_air','wrong_base','old_air'])
def test_param_guards(monkeypatch,tmp_path,failure):
    device = SimpleNamespace(enabled=False)
    writes = mock_params(monkeypatch,tmp_path,device)
    def status(diag):
        if device.enabled:
            raise RuntimeError('still enabled')
    monkeypatch.setattr(trial.hand,'status',status)
    task = SimpleNamespace(orange='air',orange_complete=False)
    if failure=='old_air':
        task.orange = 'fruit'
        import json
        (tmp_path/'orange_last_air.json').write_text(json.dumps(
            dict(profile=dict(trial.PROFILE,version=2),passed=True)))
    elif failure=='mode':
        device.control_mode = lambda:SimpleNamespace(get=lambda:2)
    elif failure=='enabled':
        device.enabled = True
    elif failure=='no_air':
        task.orange = 'fruit'
    elif failure=='wrong_base':
        device.gains[0] = (4.,.1)
    with pytest.raises(RuntimeError):
        with trial.trial_params(device,None,task):
            if failure=='changed':
                device.gains[8] = (1.25,.1)
            else:
                assert failure=='unconfirmed'
                device.enabled = True
    assert writes == []
    with pytest.raises(RuntimeError,match='悬空'):
        trial.require_air()


def test_shape_and_height_after_exchange():
    np.testing.assert_array_equal(orange_profile.preset_delta()[np.r_[0:4,16:20]],0)
    assert trial.PROFILE["kp"] == [5.]*20
    assert trial.BASE == [(5.,.1)]*20
    s = cc.height.Height.__new__(cc.height.Height)
    s.arm = SimpleNamespace(data={'once_halves':2})
    s.orange='fruit'
    s.manual=True
    s.completed=1
    for s.recovery in (False,True):
        s.ref=0.
        assert not s.at_limit(1) and not s.at_limit(-1)
        s.ref=29.8
        assert s.at_limit(1) and not s.at_limit(-1)
        s.ref=-69.8
        assert s.at_limit(-1) and not s.at_limit(1)
    s.recovery=True
    s.ref=0.
    for s.arm.data in ({'once_halves':3},{'once_halves':2,'surface_interrupted':True}):
        assert not s.at_limit(1) and s.at_limit(-1)


@pytest.mark.parametrize('action,phase',[('check','air'),('run','air'),('run','fruit')])
def test_cli(monkeypatch,action,phase):
    import sys
    from unittest.mock import Mock
    stub = Mock()
    monkeypatch.setattr(cc,'session',stub)
    args = ['cplus_control',action,'--height-70','--lift-mm','4','--speed','1.5','--orange',phase]
    monkeypatch.setattr(sys,'argv',args)
    cc.main()
    assert stub.call_args.args[1] == (action=='run')
    assert stub.call_args.kwargs == dict(lift_mm=4,fast_15=True,height_mode=False,
                                         manual_height=True,orange=phase)


@pytest.mark.parametrize('response',['slow','stuck','release','hard'])
def test_preshape_pacing(response):
    f = cc.fingers
    end = orange_profile.goal()
    target = end.copy()
    target[8] = np.deg2rad(11.53)  # last passive S1 before A at 15:39
    path = np.array([target + f.ease(i/100)*(end-target) for i in range(101)])
    pacer = trial.PresetPacer()
    writes = []
    t = 0
    def poll():
        nonlocal t
        t += 1
        q = target.copy()
        if response=='hard' and t==5:
            q[8] += np.deg2rad(2.30)
        if response!='hard' and (response!='slow' or t < 131):
            q[8] = path[0,8]
        if response=='release' and pacer.hold_since is not None:
            raise f.ReleasedRB()
        return set(),set(),q
    def run():
        return f.segment(path,f.PRESET_KEY,target,poll,lambda q:writes.append(q.copy()),
                         clock=lambda:t*.01,full=True,quick=True,one_x=True,
                         preset_requested=True,pacer=pacer)
    if response=='slow':
        np.testing.assert_allclose(run(),end)
        assert any(row['phase_rate']==0 for row in pacer.frames)
        assert any(0<row['phase_rate']<1 for row in pacer.frames)
        assert np.max(abs(np.diff(writes,axis=0))) <= np.max(abs(np.diff(path,axis=0)))/3+1e-10
    elif response=='hard':
        with pytest.raises(RuntimeError,match='跟踪偏差过大.*中指 S1'):
            run()
        assert len(writes)==4 and len(pacer.frames)==5
    elif response=='stuck':
        with pytest.raises(RuntimeError,match='保持目标.*中指 S1'):
            run()
        assert np.ptp(np.asarray(writes)[-30:,8])==0
    else:
        with pytest.raises(f.ReleasedRB):
            run()
        assert t==len(writes)+1


def test_only_orange_middle_s1_settle_threshold_changes():
    f = cc.fingers
    old = f.settle_limits(True,True)
    new = f.settle_limits(True,True,orange=True)
    assert f.right_standard()['right_hand']['joint_names'][8]=='r_middle_finger_mcp_flex'
    assert np.flatnonzero(old!=new).tolist()==[8]
    assert old[8]==.015 and new[8]==np.deg2rad(1.)
    assert new[16]==np.deg2rad(1.) and new[11]==.015
    assert trial.PROFILE['middle_s1_settle_deg']==1.


@pytest.mark.parametrize('joint,deg,passes',[(8,.8965,True),(8,1.,False),(11,.8965,False)])
def test_orange_settle_boundary(joint,deg,passes):
    f=cc.fingers
    t=0
    target=np.zeros(20)
    q=target.copy()
    q[joint]=np.deg2rad(deg)
    def poll():
        nonlocal t
        t+=1
        return set(),set(),q
    def run():
        return f.segment(np.zeros((101,20)),f.PRESET_KEY,target,poll,lambda v:None,
                         clock=lambda:t*.01,full=True,quick=True,one_x=True,
                         preset_requested=True,pacer=trial.PresetPacer(),orange=True)
    if passes:
        np.testing.assert_array_equal(run(),q)
        assert t*.01>=3.5
    else:
        with pytest.raises(RuntimeError,match='到位超时'):
            run()
