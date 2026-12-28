from types import SimpleNamespace as Obj
import pytest
import numpy as np
from cooking.real.xbox_step import StepSelector
from cooking.real.gamepad_control import Mapping, BTN_TR, ABS_RX
from .offline_receiver import ZStep


def tick(s, keys=(), presses=(), stick=0., connected=True):
    pad=Obj(buttons=dict.fromkeys(keys,True),axes={ABS_RX:stick},
            button_events=[(k,True,False) for k in presses])
    return s.tick(pad,Mapping(),connected)[1]


@pytest.mark.parametrize('button,mm',[(304,5),(305,-5)])
def test_step(button,mm):
    s=StepSelector()
    tick(s)
    tick(s,[305],[305])
    tick(s)
    assert s.frame=='flange'
    tick(s,[BTN_TR])
    a=tick(s,[BTN_TR,button],[button])
    assert np.allclose(a,[0,0,mm/1000,0,0,0])
    z=ZStep()
    tag=s.tag
    data=[0,0,mm,0,0,0]
    assert z.accept(tag,data,200,False)
    for i in range(200):
        if i%20==0:
            assert np.allclose(tick(s,[BTN_TR,button]),a)
            assert z.accept(s.tag,data,200,True)
        assert z.advance()==pytest.approx(mm*(i+1)/200)
    assert not z.accept(tag,data,200,False)
    s.finished=tag
    assert not tick(s,[BTN_TR,button]).any()
    assert not tick(s,[BTN_TR,button]).any()
    tick(s,[BTN_TR])
    assert tick(s,[BTN_TR],[button]).any() and s.tag!=tag
    assert not tick(s).any() and not s.tag
    z.cancel()
    assert not z.accept(tag,data,200,False)


@pytest.mark.parametrize('reason',['stick','disconnect','both','release'])
def test_cancel(reason):
    s=StepSelector()
    tick(s)
    tick(s,[BTN_TR])
    tick(s,[BTN_TR],[304])
    assert s.tag
    assert not tick(s,[] if reason=='release' else [BTN_TR],
                    [304,305] if reason=='both' else [],
                    float(reason=='stick'),reason!='disconnect').any()
    assert s.tag is None


@pytest.mark.parametrize('mm,cycles',[(5,200),(-5,200),(5,40)])
def test_receiver_loop(monkeypatch,mm,cycles):
    import threading
    from .offline_receiver import DeltaCtrlNode
    monkeypatch.delenv('WUJI_PAIR_ONLY',raising=False)
    n=DeltaCtrlNode.__new__(DeltaCtrlNode)
    sent=[]
    def solve(q,d,r,frame):
        assert frame==0 and d[:2]==[0,0] and not any(r) and q==[0]*7
        return True,[d[2]]+[0]*6,None
    n.__dict__.update(arm='B',robot=Obj(clear_set=lambda:True,send_cmd=lambda:True,
        set_joint_cmd_pose=lambda arm,joints:sent.append(joints[0]) is None),
        tk=Obj(solve_tcp_delta_ik=solve),kine=Obj(),dcss=None,tcp_anchor=None,
        queue_source='manual',z_step=ZStep(),qualification_static_test=False,ctrl_rate=200.,
        manual_timeout=.25,manual_smoothing_s=0.,manual_command_rate=10.,
        have_goal=False,feedback_fault=None,xbox_frames=True,lock=threading.Lock(),
        _check_tactile_guard=lambda:None,_compensate=lambda x:x,cur_joints=[0]*7,
        get_logger=lambda:Obj(info=lambda _:None),max_step_deg=2.,hil_finish=lambda *a,**kw:None)
    msg=Obj(data=[0.,0.,mm,0.,0.,0.],layout=Obj(dim=[Obj(label='xbox:z5:123')]))
    for i in range(cycles):
        if i%20==0:n.manual_delta_callback(msg)
        n.ctrl_loop()
    if cycles<200:
        n.manual_delta_callback(Obj(data=[0.]*6,layout=Obj(dim=[Obj(label='xbox:base')])))
    n.manual_delta_callback(msg)
    n.ctrl_loop()
    assert not n.have_goal and len(sent)==cycles
    assert sent==pytest.approx(np.arange(1,cycles+1)*mm/200)
    assert bool(n.z_step.done)==(cycles==200)
