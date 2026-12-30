"""No hardware. Synthetic RT at 100 Hz, SG at 2 Hz."""
import numpy as np
import pytest

from cooking.real import arm_k_ramp as k
from cooking.real import flat_home as home
from tools.real import arm_k as cli
from tools.real.backup_arm_kd import capture


class Bench:
    def __init__(self, error=0., initial=0):
        self.i = 0
        self.writes = []
        self.events = []
        self.error = error
        self.active = k.PROFILES[initial]
        self.guard = k.Monitor()
        self.problem = None

    def clock(self):
        return self.i/100

    def read(self):
        self.i += 1
        if self.writes and self.i % 50 == 0 and self.problem != 'stale':
            self.active = self.writes[-1]
        q = home.JOINTS.copy()
        cmd = q.copy()
        cmd[1] += self.error
        jac = np.eye(6,7)
        jac[1,1] = .4
        p = home.HOME.copy()
        ref = p.copy()
        ref[1,3] += 400*np.radians(self.error)
        tool = dict(tool_kine=[0.]*6, tool_dyna=home.pair.TOOL, joint_k=self.active.copy(),
                    joint_d=list(k.BACKUP_D), sg_frame=1+self.i//50)
        fb = dict(rt_frame=self.i, host_ns=self.i*10000000, q_deg=q.tolist(), qd=[0.]*7,
                  controller_cmd_deg=cmd.tolist(), reference_joint_deg=cmd.tolist(),
                  controller_state=dict(cur=2, cmd=2, err=0), controller_tool=tool,
                  tcp_pose=p.tolist(), reference_tcp_pose=ref.tolist(), jacobian=jac.tolist(),
                  jacobian_rows='v_m_per_rad,w_rad_per_rad', schema='omi-sdk04-feedback-v1',
                  arm='B', valid=True, control_armed=True, calib_mode='identity', frame='sdk_base',
                  pose_unit='mm', envelope_radius_mm=100., envelope_anchor_mm=p[:3,3].tolist())
        if self.writes:
            if self.problem == 'd':
                tool['joint_d'][1] += .01
            elif self.problem == 'target':
                fb['controller_cmd_deg'][6] += .01
                fb['reference_joint_deg'][6] += .01
            elif self.problem == 'mode':
                fb['controller_state']['cur'] = 1
            elif self.problem == 'rt':
                fb['rt_frame'] -= 1
            elif self.problem == 'move':
                fb['q_deg'][6] += .09
            elif self.problem == 'wrong' and self.i % 50 == 0:
                tool['joint_k'] = k.PROFILES[2]
        return fb

    def write(self, values):
        self.writes.append(values)
        return -1 if self.problem == 'sdk' else 0

    def held(self):
        if self.problem == 'rb' and self.writes:
            raise RuntimeError('松开 RB')

    def run(self, goal=k.FULL):
        fb, i, frames = k.stable(self.read, self.guard, clock=self.clock)
        assert len(frames) >= 3
        k.ramp(self.read, self.write, self.held, lambda *x: self.events.append(x),
               self.guard, i, goal, clock=self.clock)


def test_single_write_at_rest_and_restore():
    b = Bench(.01)
    b.run()
    assert b.writes == [list(k.PROJECT_K)]
    assert b.events[-1] == ('verified', k.FULL)
    b.run(0)
    assert b.writes[-1] == list(k.BACKUP_K)


def test_adaptive():
    b = Bench(.07)
    b.run()
    assert 1 < len(b.writes) < 10
    assert np.max(np.abs(np.diff([k.BACKUP_K]+b.writes,axis=0)[:,1]*.07)) <= k.SPRING_STEP_NM
    assert b.active == list(k.PROJECT_K)


@pytest.mark.parametrize('reason', ['d','rt','target','mode','rb','sdk','move','stale','wrong'])
def test_faults_never_send_a_second_write(reason):
    b = Bench(.07)
    b.problem = reason
    with pytest.raises(RuntimeError):
        b.run()
    assert len(b.writes) == 1
    assert not any(e == 'verified' for e,_ in b.events)


def test_refuses_loaded_arm():
    b = Bench(-.194988)
    with pytest.raises(RuntimeError, match='禁止切换'):
        b.run()
    assert not b.writes


def test_readonly():
    b = Bench()
    frames = [b.read() for _ in range(120)]
    result = capture(frames)
    result['control_publisher_counts'] = {}
    assert cli.passive_check(result, frames) == 0
    assert not b.writes


def test_sdk_single_arm(monkeypatch):
    b = Bench()
    f = b.read()
    class Robot:
        def load_tool(self, arm):
            assert arm == 1
            return f['controller_tool']
        def load_feedback(self, arm):
            assert arm == 1
            return {x:f[x] for x in ('controller_cmd_deg','q_deg','controller_state','rt_frame','qd')}
    class Kine:
        def fk(self, q):
            return f['tcp_pose']
        def jacobian(self, q):
            return f['jacobian']
    assert k.Monitor().observe(cli.snapshot(Robot(), Kine()))[0] == 0


@pytest.mark.parametrize('error,blocked', [(-.194988,True),(.01,False)])
def test_direct_check_does_not_write(monkeypatch, capsys, tmp_path, error, blocked):
    bench = Bench(error)
    monkeypatch.setattr(cli, 'require_hardware', lambda: None)
    monkeypatch.setattr(cli, 'exclusive', lambda stack: lambda: None)
    monkeypatch.setattr(cli, 'connect', lambda stack: (object(), object()))
    monkeypatch.setattr(cli, 'recording', lambda name: tmp_path/name)
    monkeypatch.setattr(cli.time, 'sleep', lambda t: None)
    def read(robot, kine):
        fb = bench.read()
        fb['servo_cmd_deg'] = fb['q_deg']
        return fb
    monkeypatch.setattr(cli,'snapshot',read)
    if blocked:
        with pytest.raises(RuntimeError, match='禁止切换'):
            cli.direct_check()
    else:
        assert cli.direct_check() == 0
    out = capsys.readouterr().out
    assert 'J2' in out and '伺服指令反馈与实测最大差 0.00000°' in out
    assert len(list(tmp_path.glob('b_k_check_*.json'))) == 1
    assert not bench.writes


def test_write_status():
    state = cli.WriteStatus()
    assert '未调用' in state.stopped()
    state.attempted = True
    assert '最终值未复核' in state.stopped()
    state.verified = True
    assert '已复核' in state.stopped()
