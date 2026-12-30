import sys
from pathlib import Path
from types import SimpleNamespace as Obj
import time
import numpy as np
import pytest
from cooking.real import xbox_hand_step as x
from cooking.real.gamepad_control import Mapping, ABS_RX
from cooking.real.xbox_step import StepSelector

def tick(h,s,keys=(),down=(),stick=0.,connected=True):
    pad=Obj(buttons=dict.fromkeys(keys,True),axes={ABS_RX:stick},
            button_events=[(k,True,False) for k in down])
    return h.tick(s,pad,Mapping(),connected)[1]

@pytest.mark.parametrize('arm,finger,sign', [(304,307,1),(305,308,-1)])
def test_independent(arm,finger,sign):
    h,s=x.HandSession(False),StepSelector()
    tick(h,s)
    tick(h,s,[311],[311])
    assert tick(h,s,[311,arm],[arm])[2] == sign*.005
    tag=s.tag
    for down in ([finger],[],[]):
        assert tick(h,s,[311,finger],down)[2] == sign*.005
        assert s.tag==tag and h.used[finger]==1
    assert not tick(h,s).any() and not s.tag and h.stop.is_set()
    tick(h,s,[311],[311])
    assert tick(h,s,[311,finger],[finger],1.).any()
    assert h.used[finger]==2
    assert not tick(h,s,connected=False).any() and h.stop.is_set()

def test_worker(monkeypatch):
    from cooking.real import wuji_pair as p
    from cooking.real import wuji_combo as c
    calls=[]
    q=np.zeros(20)
    monkeypatch.setattr(p.hand,'position',lambda s:q.copy())
    monkeypatch.setattr(p.hand,'status',lambda *a:None)
    path=np.zeros((101,20))
    path[:,4:8]=.01
    monkeypatch.setattr(x.jog,'paths',lambda *a:{307:[path],308:[]})
    h,s=x.HandSession(True),StepSelector()
    h.diag=h.states=None
    h.combo=c.Combo()
    pub=Obj(send=lambda a:calls.append('send'),close=lambda:calls.append('close'))
    h.h=Obj(joint_command=lambda:Obj(publish=lambda:pub),
            enable=lambda joints:calls.append('enable'),disable=lambda joints:calls.append('disable'))
    try:
        tick(h,s)
        tick(h,s,[311],[311])
        assert h.ready.wait(.2)
        time.sleep(.03)
        tick(h,s,[311,307],[307])
        time.sleep(.04)
        assert h.combo.used[307]==1
        tick(h,s)
        h.worker.join(timeout=1)
        assert not h.worker.is_alive() and calls[-2:]==['disable','close']
        tick(h,s)
        tick(h,s,[311],[311])
        assert h.ready.wait(.2)
        # Exit while holding RB, as in the Ctrl+C cleanup path.
    finally:
        h.close()
    assert calls.count('enable')==calls.count('disable')==2 and calls[-2:]==['disable','close']


def test_level_gate():
    gate=x.LevelGate()
    def call(t,keys=(),down=(),deg=4,old=False,dx=0):
        a=np.deg2rad(90-deg)
        pose=np.eye(4)
        pose[0,3]=dx
        pose[:2,:2]=[[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]]
        j=np.zeros((6,7))
        j[3:,6]=pose[:3,0]
        fb=dict(arm='B',frame='sdk_base',pose_unit='mm',calib_mode='identity',
                jacobian_rows='v_m_per_rad,w_rad_per_rad',jacobian=j,tcp_pose=pose,
                valid=True,control_armed=True,host_ns=time.time_ns())
        pad=Obj(buttons=dict.fromkeys(keys,True),axes={},
                button_events=[(k,True,False) for k in down])
        return gate.tick(pad,Mapping(),True,(t-int(old),fb),t)
    rb,both=(311,),(311,318)
    assert not any(call(0,both,both))
    for t in (1,3,5):
        call(t)
        call(t+.1,rb,rb)
        call(t+.2,rb)
        assert not any(call(t+.3,both,(318,)))
        if t==3:
            with pytest.raises(RuntimeError):
                call(t+.8,both,old=True)
            assert not any(call(t+.9,rb))
            continue
        assert call(t+.8,both)==pytest.approx([0]*5+[.05])
        if t==1:
            assert not any(call(t+.9,rb))
    assert call(5.9,both,dx=.6)[:3]==pytest.approx([-.02,0,0])
    assert not any(call(6,both,deg=.1))
    assert not any(call(7,both))
    assert call(8,deg=.1) is None and gate.state=='locked'
    assert call(9,both) is None
    assert gate.translation([1,2,3,4,5,6])==[1,2,3,0,0,0]

    gate=x.LevelGate()
    call(10)
    call(10.1,rb,rb)
    call(10.2,both,(318,))
    assert not any(call(10.7,both,dx=1.01))
    assert gate.state=='stopped'
    call(11)
    assert not any(call(12,rb,rb)) and gate.state=='stopped'


def test_level_manual_translation_boost():
    from cooking.real.xbox_hand_step import LevelGate
    gate = LevelGate()
    assert gate.translation([1.]*6, boost=True) == [0.]*6
    gate.state = 'locked'
    assert gate.translation([.5,0,0,1,2,3], boost=True) == [.6,0,0,0,0,0]
    for z in (1., 2.5, 5., -5.):
        assert gate.translation([0,0,z,1,2,3]) == [0,0,z,0,0,0]


@pytest.mark.parametrize('reason',['RB 未按住','摇杆未回中','手柄断开'])
def test_pending_stop(reason,capsys):
    h,s = x.HandSession(False,cycle=True),StepSelector()
    tick(h,s)
    tick(h,s,[311],[311])
    tick(h,s,[311,307],[307])
    h.walk.pending = 308
    h.walk.deadline = time.monotonic()+.4
    assert not tick(h,s,[308] if reason=='RB 未按住' else [311,308],
                    stick=float(reason=='摇杆未回中'),connected=reason!='手柄断开').any()
    assert h.stop.is_set() and reason in capsys.readouterr().out
    assert not tick(h,s,[311,308]).any()
