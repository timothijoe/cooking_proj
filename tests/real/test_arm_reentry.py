"""No device access. Fake SDK retains the old target until re-entering impedance."""
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real.arm_reentry import Reentry
from cooking.real.arm_stiffness import BACKUP_K, BACKUP_D, PROJECT_K
from cooking.real import flat_home as home
from tools.real.arm_reenter import sample


class Bench:
    def __init__(self, fault=None):
        self.i = 0
        self.calls = []
        self.fault = fault
        self.mode = 2
        self.task = Reentry(self.read, clock=lambda: self.i/100)
        self.events = []

    def switch_to_idle(self, arm, timeout):
        self.calls.append(('idle',arm,timeout))
        if self.fault == 'idle_rejected':
            return -1
        if self.fault != 'no_idle':
            self.mode = 0
        return 0

    def switch_to_imp_joint_mode(self, arm, timeout, vel, acc, k, d):
        assert self.mode == 0
        self.calls.append(('imp',arm,timeout,vel,acc,k,d))
        if self.fault == 'imp_rejected':
            return -1
        self.mode = 2
        return 0

    def current_state(self, arm):
        assert arm == 1
        return self.mode

    def read(self):
        self.i += 1
        after = len(self.calls) == 2
        idle = self.mode == 0
        q = home.JOINTS.copy()
        if idle and self.fault == 'drift':
            q[4] += .12
        cmd = q.copy()
        if not after or self.fault == 'old_echo':
            cmd[1] -= .194
        p = home.HOME.copy()
        ref = p.copy()
        jac = np.eye(6,7)
        jac[1,1] = .5
        ref[:3,3] += 1000*jac[:3]@np.radians(cmd-q)
        tool = dict(sg_frame=self.i//5+1, tool_dyna=home.pair.TOOL, tool_kine=[0.]*6,
                    joint_k=list(PROJECT_K if after else BACKUP_K), joint_d=list(BACKUP_D),
                    vel_ratio=8.,acc_ratio=12.,imp_type=1,low_speed_flag=1,joint_imp_ffd_ratio=[0]*7)
        if self.fault == 'low' and idle:
            tool['low_speed_flag'] = 0
        if self.fault == 'bad_ratio':
            tool['vel_ratio'] = 0.
        if self.fault == 'd' and after:
            tool['joint_d'][0] = .3
        if self.fault == 'k' and after:
            tool['joint_k'] = list(BACKUP_K)
        if self.fault == 'ratio_changed' and after:
            tool['acc_ratio'] = 11.
        if self.fault == 'stale' and idle:
            tool['sg_frame'] = self.task.last['controller_tool']['sg_frame']
        return dict(arm='B',sdk_mode=self.mode,rt_frame=self.i,
                    controller_state=dict(cur=self.mode,cmd=self.mode,err=int(idle and self.fault=='fault')),
                    controller_tool=tool, tcp_pose=p.tolist(), reference_tcp_pose=ref.tolist(),
                    q_deg=q.tolist(),qd=[0.]*7,controller_cmd_deg=cmd.tolist(),
                    reference_joint_deg=cmd.tolist(),jacobian=jac.tolist(),
                    jacobian_rows='v_m_per_rad,w_rad_per_rad')

    def held(self):
        if self.fault == 'release' and self.mode == 0:
            raise RuntimeError('RB released')

    def run(self):
        return self.task.run(self, self.held, lambda key, fb: self.events.append(key))


def test_reentry():
    b = Bench()
    b.run()
    assert b.calls == [('idle',1,0), ('imp',1,0,8.,12.,list(PROJECT_K),list(BACKUP_D))]
    assert b.events == ['before_idle','idle','verified']


@pytest.mark.parametrize('fault,count', [
    ('bad_ratio',0), ('idle_rejected',1), ('no_idle',1), ('fault',1), ('low',1),
    ('release',1), ('drift',1), ('stale',1), ('imp_rejected',2), ('d',2), ('k',2),
    ('ratio_changed',2), ('old_echo',2),
])
def test_fail_closed(fault,count):
    b = Bench(fault)
    with pytest.raises(RuntimeError):
        b.run()
    assert len(b.calls) == count
    assert 'verified' not in b.events


def test_adapter_preserves_live_ratios_and_selects_only_b():
    b = Bench()
    fb = b.read()
    tool = fb.pop('controller_tool')
    arm = dict(set=tool,get=dict(low_speed_flag=1))
    native = SimpleNamespace(get_sg_dict=lambda:dict(frame_serial=1,arms=[{},arm]),
                             current_state=b.current_state)
    def load(i):
        assert i == 1
        return fb
    robot = SimpleNamespace(native=native,load_feedback=load)
    kine = SimpleNamespace(fk=lambda q:home.HOME.tolist(),jacobian=lambda q:fb['jacobian'])
    result = sample(robot,kine)
    assert result['controller_tool']['vel_ratio'] == 8.
    assert result['controller_tool']['acc_ratio'] == 12.
    assert result['controller_tool']['joint_d'] == list(BACKUP_D)


@pytest.mark.parametrize('wrong', [False, True])
def test_raw_transition_states(wrong):
    b = Bench()
    seen = set()
    def read():
        row = b.read()
        if b.calls and b.mode not in seen:
            seen.add(b.mode)
            row['sdk_mode'] = 101
            row['controller_state']['cur'] = 103 if wrong else (109 if b.mode == 0 else 102)
        return row
    b.task.read = read
    if wrong:
        with pytest.raises(RuntimeError, match='意外模式'):
            b.run()
        assert len(b.calls) == 1
    else:
        b.run()
        assert seen == {0,2}
        assert b.events[-1] == 'verified'


@pytest.mark.parametrize('case', ['waiting','pressed','held','repeat','moving','idle','after'])
def test_speed_recheck_requires_new_press_and_never_repeats_mode_request(monkeypatch, case):
    from tools.real import arm_reenter as ui
    from cooking.real.arm_reentry import SpeedExcursion
    b = Bench()
    monkeypatch.setattr(ui,'receiver_present',lambda:False)
    rb = ui.RB
    def read():
        row = b.read()
        if ((case == 'waiting' and b.i == 101) or
            (case in ('pressed','held','repeat','moving') and b.i == 120) or
            (case == 'repeat' and b.i == 225) or
            (case == 'idle' and len(b.calls) == 1) or
            (case == 'after' and len(b.calls) == 2)):
            row['qd'][5] = -.5
            if case == 'moving':
                row['q_deg'][5] += .1
        return row
    def keys(pad, *, allow_release=False):
        if case == 'waiting' and b.i < 235:
            return set(), set()
        if case in ('idle','after') and b.i > 105:
            return {rb}, set()
        if b.i == 105 or b.i == 235:
            return {rb}, {rb}
        if 105 < b.i < 125 or b.i > 235 or (case == 'held' and b.i >= 105):
            return {rb}, set()
        return set(), set()
    monkeypatch.setattr(ui,'buttons',keys)
    b.task.read = read
    events = []
    def run():
        return ui.onsite(b.task,b,None,lambda key,fb:events.append((key,fb['rt_frame'])))
    if case in ('waiting','pressed'):
        run()
        assert [call[0] for call in b.calls] == ['idle','imp']
        assert events[0][0].startswith('速度复核 J6')
        assert events[1][0] == 'before_idle' and events[1][1] >= 335
    elif case in ('moving','held'):
        with pytest.raises(RuntimeError,match='关节相对|等待松开'):
            run()
        assert not b.calls
    else:
        with pytest.raises(SpeedExcursion,match='J6.*-0.500000'):
            run()
        assert len(b.calls) == {'repeat':0,'idle':1,'after':2}[case]
        assert b.task.recent[-1]['qd'][5] == -.5
