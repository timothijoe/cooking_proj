import numpy as np
import pytest
from cooking.real.arm_stiffness import BACKUP_K, BACKUP_D, PROJECT_K, check_backup, check_unloaded, review
from cooking.real import flat_home as home
from tools.real.backup_arm_kd import capture
from tools.real.arm_hand_sim import paths


def frame(i):
    return dict(host_ns=10_000_000*i, rt_frame=i, arm='B', valid=True, control_armed=True,
                calib_mode='identity',frame='sdk_base',pose_unit='mm',
                controller_state=dict(cur=2,cmd=2,err=0),
                controller_tool=dict(tool_kine=[0]*6, tool_dyna=home.pair.TOOL,
                                     joint_k=list(BACKUP_K),joint_d=list(BACKUP_D), sg_frame=i//50),
                tcp_pose=home.HOME.tolist(),reference_tcp_pose=home.HOME.tolist(),
                q_deg=home.JOINTS.tolist(), controller_cmd_deg=home.JOINTS.tolist(),
                reference_joint_deg=home.JOINTS.tolist(),
                jacobian_rows='v_m_per_rad,w_rad_per_rad',jacobian=np.eye(6,7).tolist())


def test_k_backup_roundtrip_and_review():
    rows=[frame(i) for i in range(101)]
    b=capture(rows)
    check_backup(b)
    r=review(b['latest_feedback'])
    assert r['profile_k']==list(PROJECT_K) and r['preserved_d']==list(BACKUP_D)
    assert b['joint_k']==list(BACKUP_K)
    check_unloaded(r)
    b['joint_k'][1]=6.
    with pytest.raises(ValueError):
        check_backup(b)


@pytest.mark.parametrize('problem',['k','sg','rt','arm','short','d'])
def test_backup_rejects_mixed_data(problem):
    rows=[frame(i) for i in range(101)]
    if problem in ('k','d'):
        rows[42]['controller_tool']['joint_'+problem][0]+=.1
    elif problem=='sg':
        rows[-1]['controller_tool']['sg_frame']=1
    elif problem=='rt':
        rows[-1]['rt_frame']=99
    elif problem=='arm':
        rows[55]['arm']='A'
    else:
        rows=rows[:98]
    with pytest.raises((RuntimeError,ValueError)):
        capture(rows)


def test_reference_still_loaded():
    f=frame(1)
    f['jacobian'][1][1]=0.
    f['jacobian'][2][1]=.47
    f['reference_tcp_pose'][2][3]-=1.44
    for key in ['controller_cmd_deg','reference_joint_deg']:
        f[key][1]-=.1758
    result=review(f)
    assert result['spring_delta_nm'][1]==pytest.approx(-.5274)
    with pytest.raises(RuntimeError,match='禁止切换'):
        check_unloaded(result)


@pytest.mark.parametrize('distance',[5,10])
def test_cplus_full_cycle(distance):
    plan,peak=paths(distance)
    assert peak<8.
    np.testing.assert_allclose(plan[0,-1],plan[1,0])
    np.testing.assert_allclose(plan[1,-1],home.CPLUS_RAD)
    assert not np.any(np.diff(plan[:,:,:4],axis=1))
    assert not np.any(np.diff(plan[:,:,16:],axis=1))
