"""State-machine contracts independent of any simulated object."""
import ast
import inspect
import numpy as np
from cooking.sim2real.potato_expert import Expert,Settings,DT


class LinearHand:
    def points(self,wrist,q):
        # Independent fictitious fingertip coordinates for unit-level state tests.
        return np.array([q[4:7],q[8:11],q[12:15]])+np.array([0,wrist[0]*1000,wrist[1]*1000])
    def solve(self,wrist,goals,seed):
        q=seed.copy()
        for i in range(3):q[4+4*i:7+4*i]=goals[i]-[0,wrist[0]*1000,wrist[1]*1000]
        return q,0.


def controller():return Expert(LinearHand(),np.zeros(20),np.zeros(4),np.zeros(20),adaptive=False)


def test_free_tracking_does_not_confirm_support():
    c=controller()
    for _ in range(100):
        c.update(c.qcmd.copy(),np.zeros(20),c.wrist.copy())
    assert not c.contact.any()
    assert c.phase=='seek' and c.round==0


def test_missing_support_freezes_horizontal_progress():
    c=controller();c.phase='travel';c.round=1
    before=c.wrist[0]
    for _ in range(100):c.update(c.qcmd.copy(),np.zeros(20),c.wrist.copy())
    assert c.wrist[0]==before


def test_no_lift_until_all_three_cues_persist():
    c=controller()
    for _ in range(100):
        q=c.qcmd.copy();q[6]=q[10]=q[14]=0
        q[6]+=1.;q[10]+=1.
        q[14]=c.qcmd[14]
        c.update(q,np.zeros(20),c.wrist.copy())
    assert c.phase=='seek'


def test_invalid_feedback_latches_and_freezes():
    c=controller();q=np.full(20,np.nan)
    w0=c.wrist.copy();cmd0=c.qcmd.copy()
    c.update(q,np.zeros(20),w0)
    assert c.phase=='fault'
    w,cmd,_=c.update(np.zeros(20),np.zeros(20),w0)
    np.testing.assert_array_equal(w,w0);np.testing.assert_array_equal(cmd,cmd0)


def test_controller_api_has_no_object_or_force_inputs():
    assert list(inspect.signature(Expert.update).parameters)==['self','q','velocity','measured_wrist']
    tree=ast.parse(inspect.getsource(inspect.getmodule(Expert)))
    prohibited={'contactForce','mj_contactForce','qfrc_constraint','qfrc_actuator','contact','ncon'}
    # Controller's own boolean contact history is allowed; MuJoCo contact access is not.
    for n in ast.walk(tree):
        if isinstance(n,ast.Attribute):
            assert n.attr not in prohibited-{'contact'}
            if n.attr=='contact':assert isinstance(n.value,ast.Name) and n.value.id=='self'


def test_unreachable_target_is_rejected_without_command_jump():
    c=controller()
    class Unreachable(LinearHand):
        def solve(self,wrist,goals,seed):return seed+.1,2.
    c.kin=Unreachable()
    w0,cmd0=c.wrist.copy(),c.qcmd.copy()
    w,cmd,_=c.update(cmd0,np.zeros(20),w0)
    assert c.phase=='fault' and c.reason.startswith('IK error')
    np.testing.assert_array_equal(w,w0);np.testing.assert_array_equal(cmd,cmd0)


def test_probe_limit_reason_is_preserved():
    c=controller();c.age=16.;c.goal[:,2]=-c.cfg.max_seek_mm
    c.update(c.qcmd.copy(),np.zeros(20),c.wrist.copy())
    assert c.phase=='fault' and c.reason=='probe travel limit'
