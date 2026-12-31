"""Synthetic buttons and ideal travel feedback. Never open a device."""
import numpy as np
import pytest

from cooking.sim2real.cplus_position import Exchange
from cooking.real.poses.cplus import CPLUS_RAD
from tools.real.arm_hand_sim import paths


@pytest.fixture(scope='module')
def table():
    return paths(5.,back=np.array([-.3,0.,np.sqrt(.91)]))[0]


def test_one_press_and_no_queued_cycle(table):
    task = Exchange(table)
    for _ in range(10):
        task.update(True,True,0.)
    assert not task.busy
    task.update(True,False,0.)
    for i in range(800):
        # Click again during the motion and hold through completion.
        task.update(True,i==0 or i>=60,task.reference)
        np.testing.assert_array_equal(task.hand[:4],CPLUS_RAD[:4])
        np.testing.assert_array_equal(task.hand[16:],CPLUS_RAD[16:])
    assert task.cycles == 1 and not task.busy and task.reference == 5.
    np.testing.assert_allclose(task.hand,CPLUS_RAD,atol=1e-10)
    task.update(True,False,task.reference)
    for i in range(800):
        task.update(True,i==0,task.reference)
    assert task.cycles == 2 and task.reference == 10.


@pytest.mark.parametrize('at',[15,135,365,510])
def test_release_cancels_both_targets(table,at):
    task = Exchange(table)
    task.update(True,False,0.)
    for i in range(at):
        task.update(True,i==0,task.reference)
    wrist,hand = task.reference,task.hand.copy()
    task.update(False,False,wrist)
    task.update(True,False,wrist)
    task.update(True,True,wrist)
    assert task.cancelled and not task.busy and task.reference == wrist
    np.testing.assert_array_equal(task.hand,hand)


def test_no_lowering_on_stalled_wrist(table):
    task = Exchange(table)
    task.update(True,False,0.)
    with pytest.raises(RuntimeError,match='取消落指'):
        for i in range(500):
            task.update(True,i==0,0.)
    assert task.phase == 20 and task.cycles == 0


@pytest.mark.parametrize('height,ticks', [(3,47),(4,47),(5,57)])
def test_lift_options(height,ticks):
    from cooking.real import flat_home,omi_wrist_jog
    from cooking.real.wuji_mount import palm_rotation
    from cooking.real.wuji_right import Model
    axis = -omi_wrist_jog.forward(flat_home.HOME)
    plan,peak = paths(5.,back=axis,lift_mm=height)
    assert peak < 8.
    if height==3:
        np.testing.assert_array_equal(plan,paths(5.,back=axis)[0])
    robot = Model()
    R = palm_rotation(flat_home.HOME[:3,:3])
    for half in (0,1):
        for i in (1,2,3):
            sl = slice(4*i,4*i+4)
            tip = R@robot.fk(i,plan[half,0,sl])
            for phase in (20,50,80,100):
                diff = R@robot.fk(i,plan[half,phase,sl])-tip
                expected = height if (i==1)==(half==0) and phase!=100 else 0.
                assert abs(diff[1]-expected)<.04
    task = Exchange(plan,quick=True,lift_mm=height)
    assert task.lift==ticks
    task.update(True,False,0.)
    for k in range(800):
        before = task.hand.copy()
        task.update(True,k==0,task.reference)
        assert np.degrees(abs(task.hand-before).max())/.005 <= 27.00001
    assert task.cycles==1 and task.reference==5.
    np.testing.assert_array_equal(task.hand,CPLUS_RAD)


@pytest.mark.parametrize('height',[0,2,3.5,6,np.nan])
def test_invalid_lift(height):
    with pytest.raises(ValueError):
        paths(5.,lift_mm=height)


def test_fast_strokes_and_fresh_sample_gate():
    from cooking.sim2real.cplus_position import fast_strokes
    plan,_ = paths(5.,back=np.array([-.3,0.,np.sqrt(.91)]),lift_mm=4)
    strokes = fast_strokes(plan)
    for tab,pair,ticks in zip(plan,strokes,(36,38),strict=True):
        for phases,first in zip(pair,(0,80),strict=True):
            assert len(phases)==ticks+1 and phases[0]==first and phases[-1]==first+20
            q = np.stack([np.interp(phases,np.arange(101),col) for col in tab.T])
            assert np.degrees(abs(np.diff(q)).max())/.005 < 27.
    with pytest.raises(ValueError):
        Exchange(plan,quick=True,lift_mm=3,strokes=strokes)
    t = Exchange(plan,quick=True,lift_mm=4,strokes=strokes)
    t.update(True,False,0.)
    for i in range(t.lift):
        t.update(True,i==0,0.)
    assert t.phase==20
    for i in range(12):
        t.update(True,False,2.49,fresh=i%3==0)
    assert t.lower_start is None
    t.update(True,False,2.49,hand_error=1.)
    for i in range(10):
        t.update(True,False,2.49,fresh=i%2==0)
    assert t.lower_start==t.tick
    for _ in range(t.lift):
        t.update(True,False,2.49)
    assert t.phase==100 and t.stage==0
    with pytest.raises(RuntimeError,match='落指复核'):
        for _ in range(80):
            t.update(True,False,2.49,hand_error=1.)
    assert not t.cycles and not t.stage


def test_fast_wrist_ack_and_stall():
    from types import SimpleNamespace
    from cooking.real.cplus_once import Single
    fb = dict(position_bootstrap=True,controller_cmd_deg=[0.]*7,reference_joint_deg=[0.]*7)
    t = Single.__new__(Single)
    t.task = SimpleNamespace(tick=40,lift=36,stage=0)
    t.arm = SimpleNamespace(data=fb)
    t.strokes = True
    t.axis = np.array([0.,0.,1.])
    t.tag,t.stopped,t.ref,t.actual = None,-1,0.,0.
    for i in range(8):
        assert 0 < t.drive(i*.01,.01) <= 1.
    fb['position_bootstrap'] = False
    assert 1. < t.drive(.08,.01) < 1.5
    t.ref = .501
    with pytest.raises(RuntimeError,match='起步未跟随'):
        t.drive(.09,.01)
