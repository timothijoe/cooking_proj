import sys
from pathlib import Path
import numpy as np
import pytest
from cooking.real.wuji_right import Plan

@pytest.mark.parametrize('center', [False,True])
def test_alternating(center):
    p=Plan(np.tile([.4,0.,.55,.25],5),center)
    for stage,still in [(0,[0,2,3,4]),(1,[0,1,4])]:
        q=p.q.copy()
        with pytest.raises(ValueError):p.move(1-stage)
        assert np.array_equal(q,p.q)
        d=p.move(stage)
        assert np.all(p.trajectory[:,still,:]==q[still,:])
        assert np.allclose(p.trajectory[-1],p.q)
        assert np.allclose(d.mean(0),np.array([0.,0.,1.])*(5 if center else (stage+1)*5/3),atol=.02)
        assert np.allclose(d[[0] if stage==0 else [1,2]], np.array([0.,0.,1.])*(15/(stage+1) if center else 5),atol=.02)

def test_invalid():
    with pytest.raises(ValueError):Plan([np.nan]*20)

@pytest.mark.parametrize('scenario',['pair','release','wrong','fault'])
def test_trial(monkeypatch,scenario):
    from unittest.mock import MagicMock
    from cooking.real import wuji_air as a
    q=np.tile([.16,-.16,.74,.61],5)
    hand=MagicMock()
    sent=[]
    def send(commands):
        q[:]=[c.position for c in commands]
        sent.append(q.copy())
    hand.joint_command.return_value.publish.return_value.send.side_effect=send
    def controls(_):
        n=len(sent)
        if hand.enable.call_count==0:
            controls.i+=1
            if controls.i==1:return set(),set()
            return {311},{311}
        if n==4 and scenario=='release':return set(),set()
        if n==4 and scenario=='fault':raise RuntimeError('disconnect')
        key=308 if n==150 or scenario=='wrong' else 307
        if n in (4,150):return {311,key},{key}
        return {311},set()
    controls.i=0
    monkeypatch.setattr(a,'controls',controls)
    monkeypatch.setattr(a,'position',lambda _:q.copy())
    monkeypatch.setattr(a,'status',lambda *args:None)
    monkeypatch.setattr(a.time,'sleep',lambda _:None)
    if scenario in ('wrong','fault'):
        with pytest.raises(RuntimeError):a.trial(hand,None,None,None)
    else:a.trial(hand,None,None,None)
    hand.disable.assert_called_once_with(joints=a.MASK)
    if scenario=='pair':
        assert len(sent)>275
        assert np.allclose(sent[0][8:],sent[140][8:])
        assert np.allclose(sent[140][:8],sent[-1][:8])
        assert not np.allclose(sent[0][8:16],sent[-1][8:16])
    else:assert np.allclose(sent[0],sent[-1])

def test_wait_drains_both_streams(monkeypatch):
    from cooking.real import wuji_air as a
    calls=[]
    events=iter([(set(),set())]*400+[({311},{311})])
    monkeypatch.setattr(a,'controls',lambda pad:next(events))
    monkeypatch.setattr(a.time,'sleep',lambda t:None)
    monkeypatch.setattr(a,'status',lambda d:calls.append(d))
    def position(s):
        calls.append(s)
        return len(calls)
    monkeypatch.setattr(a,'position',position)
    assert a.wait_for_rb(None,'pose','diag')==804
    assert calls==['diag','pose']*402

def test_feedback_rejects_old_frame_and_callback_error():
    from unittest.mock import MagicMock
    from cooking.real import wuji_air as a
    stream=a.Feedback(MagicMock())
    stream.push(MagicMock())
    with pytest.raises(RuntimeError,match='反馈超时'):
        a.latest(stream,.001)
    stream.fail('断开')
    with pytest.raises(RuntimeError,match='断开'):
        a.latest(stream,.001)

def test_timeout_before_enable(monkeypatch):
    from cooking.real import wuji_air as a
    from unittest.mock import MagicMock
    hand=MagicMock()
    monkeypatch.setattr(a,'controls',lambda pad:(set(),set()))
    monkeypatch.setattr(a,'clock',iter([0,31]).__next__)
    a.trial(hand,None,None,None)
    hand.enable.assert_not_called()
    hand.joint_command.assert_not_called()

def test_release_during_enable(monkeypatch):
    from cooking.real import wuji_air as a
    from unittest.mock import MagicMock
    hand=MagicMock()
    q=np.tile([.16,-.16,.74,.61],5)
    monkeypatch.setattr(a,'wait_for_rb',lambda *args:q)
    monkeypatch.setattr(a,'position',lambda stream:q)
    monkeypatch.setattr(a,'status',lambda *args:None)
    events=iter([(set(),set()),({311},set()),(set(),set())])
    monkeypatch.setattr(a,'controls',lambda pad:next(events))
    a.trial(hand,None,None,None)
    hand.enable.assert_called_once_with(joints=a.MASK)
    hand.disable.assert_called_once_with(joints=a.MASK)
    assert hand.joint_command.return_value.publish.return_value.send.call_count==1
