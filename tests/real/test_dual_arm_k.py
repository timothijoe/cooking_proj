"""Synthetic A/B feedback and SDK objects only."""
from types import SimpleNamespace

import pytest

from cooking.real.arm_k_ramp import FIRM_PROFILES, FULL
from ros2.arm_delta_cmd.arm_delta_cmd.joint_impedance import PROJECT_K, PROJECT_D
from ros2.arm_delta_cmd.arm_delta_cmd.sdk04 import Robot04
from tools.real.dual_arm_k import sample, summarize


def test_project_target_and_sg_rounding():
    assert PROJECT_K == (6.,6.,6.,5.,3.,3.,2.) and PROJECT_D == (.3,)*7
    assert FIRM_PROFILES[FULL] == (list(PROJECT_K), [.300000012]*7)
    rows = feedback()
    result = summarize(rows)
    assert not result['A']['matched'] and result['B']['matched']
    assert all(r['joint_impedance'] for r in result.values())
    rows[10]['B']['state']['err'] = 2
    result = summarize(rows)
    assert result['B']['matched'] and not result['B']['joint_impedance']


def feedback():
    rows = []
    for i in range(1,101):
        rt = dict(frame_serial=i, arms=[])
        sg = dict(frame_serial=1+i//40, arms=[])
        for j in (0,FULL):
            k,d = FIRM_PROFILES[j]
            sg['arms'].append(dict(set=dict(joint_k=k.copy(), joint_d=d.copy(), imp_type=1,
                                            tool_dyna=[1.]*10, tool_kine=[0.]*6),
                                   get=dict(low_speed_flag=1)))
            rt['arms'].append(dict(state=dict(cur=2,cmd=2,err=0),cmd=dict(joint_pos=[0.]*7),
                                   fb=dict(fb_pos=[0.]*7, fb_vel=[0.]*7)))
        rows.append(sample(SimpleNamespace(get_sg_dict=lambda:sg, get_rt_dict=lambda:rt)))
    return rows


@pytest.mark.parametrize('problem', ['k','d','sg','rt','short'])
def test_inconsistent_backup(problem):
    rows = feedback()
    if problem == 'k':
        rows[3]['A']['joint_k'][0] = 2.
    if problem == 'd':
        rows[13]['B']['joint_d'][4] = .1
    if problem == 'sg':
        for r in rows:
            r['sg'] = 3
    if problem == 'rt':
        rows[-1]['rt'] = 20
    if problem == 'short':
        rows.pop()
    with pytest.raises(RuntimeError):
        summarize(rows)


@pytest.mark.parametrize('side,index', [('A',0),('B',1)])
def test_joint_impedance_validated_before_sdk(side,index):
    calls = []
    native = SimpleNamespace(current_state=lambda _:2,
                             switch_to_imp_joint_mode=lambda *args:calls.append(args) or 0)
    robot = Robot04(None,native=native)
    with pytest.raises(ValueError,match='J1 D'):
        robot.switch_mode(side,3,PROJECT_K,PROJECT_K)
    with pytest.raises(ValueError,match='J3 K'):
        robot.switch_mode(side,3,[6.,6.,6.1,5.,3.,3.,2.],PROJECT_D)
    assert not calls
    assert robot.switch_mode(side,3,PROJECT_K,PROJECT_D)
    assert calls == [(index,2000,10.,10.,list(PROJECT_K),list(PROJECT_D))]
