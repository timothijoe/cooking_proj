from copy import deepcopy

import numpy as np
import pytest

from cooking.real import flat_home as h
from cooking.real.arm_response import response, summary
from tools.real.arm_response import start_response


def sample(i, move=0., tracking=0., bias=.03):
    actual, ref = h.HOME.copy(),h.HOME.copy()
    actual[2,3] += tracking
    ref[2,3] += move+bias
    q = np.zeros(7)
    q[1] = tracking/8.
    target = q.copy()
    target[1] = (move+bias)/8.
    jac = np.zeros((6,7))
    jac[2,1] = np.degrees(.008)
    return dict(rt_frame=i,host_ns=i*100000000,
                q_deg=q.tolist(),reference_joint_deg=target.tolist(),
                controller_cmd_deg=target.tolist(),servo_cmd_deg=q.tolist(),
                tcp_pose=actual.tolist(),reference_tcp_pose=ref.tolist(),
                jacobian=jac.tolist(),jacobian_rows='v_m_per_rad,w_rad_per_rad',
                controller_tool=dict(joint_k=[3.]*7,joint_d=[.18]*7))


def test_dynamic_j2_lag_cancels_initial_offset_and_interpolates():
    r = response([sample(1), sample(2,-1.,-.2), sample(3,-1.1,-1.)])
    assert r['dominant_z_joint']==2 and r['max_residual_mm'] < 1e-10
    assert r['peak_z_terms_mm'][1]==pytest.approx(-.8)
    assert r['j2_measured_at_0p075_deg']==pytest.approx(-.015)
    assert r['max_servo_measured_deg']==r['max_ref_echo_deg']==0
    assert r['joint_k'][1]==3.
    assert 'J2 约 -0.800' in summary(r)


def test_do_not_blame_joint_when_echo_disagrees():
    row = sample(2,1.)
    row['controller_cmd_deg'] = sample(1)['controller_cmd_deg']
    r = response([sample(1),row])
    assert r['max_ref_echo_deg']==pytest.approx(.125)
    assert r['max_residual_mm'] > .9 and '其中' not in summary(r)
    assert r['j2_measured_at_0p075_deg'] is None


@pytest.mark.parametrize('bad',[dict(host_ns=1),dict(rt_frame=1),
                               dict(q_deg=[np.nan]*7),dict(servo_cmd_deg=[1]*6)])
def test_reject_invalid_frames(bad):
    with pytest.raises(ValueError):
        response([sample(1),sample(2)|bad])


def test_legacy_xyz_and_no_servo():
    rows = [sample(1),sample(2,.8,.1)]
    for r in rows:
        for prefix, dest in [('', 'actual_'), ('reference_', 'reference_')]:
            r[dest+'xyz_mm'] = np.asarray(r.pop(prefix+'tcp_pose'))[:3,3].tolist()
        del r['servo_cmd_deg'],r['jacobian']
    result = response(rows)
    assert result['end_measured_dz_mm'] == pytest.approx(.1)
    assert 'max_servo_measured_deg' not in result and 'peak_z_terms_mm' not in result


def test_report_both_legs_independently(capsys):
    t = h.RetreatTrace()
    for f,phase in [(sample(1),None),(sample(2,1.,.9),'out'),(sample(3),'home')]:
        t.observe(f)
        t.rows[-1]['phase'] = phase
    before = deepcopy(t.rows)
    t.response_report()
    text = capsys.readouterr().out
    assert '退腕诊断' in text and '回程诊断' in text
    assert 'J2 约 +0.100' in text and 'J2 约 -0.100' in text
    assert t.rows==before


def test_empirical_start_stops_at_stall_or_data_boundary():
    r = start_response([sample(1),sample(2,1.)],True)
    assert '没有持续接近' in r['result'] and r['time_s']==2.
    assert r['requested_dz_mm'] <= .63
    r = start_response([sample(1),sample(2,.1,.1)],True)
    assert '未外推' in r['result']
    with pytest.raises(ValueError):
        start_response([sample(1),sample(2,-1.)],True)


def test_attitude_does_not_mask_stuck_translation():
    p = h.HOME.copy()
    p[2,3]+=5.
    def tilt(deg):
        c,s = np.cos(np.radians(deg)),np.sin(np.radians(deg))
        out=p.copy()
        out[:3,:3] = np.array([[c,-s,0],[s,c,0],[0,0,1]])@p[:3,:3]
        return out
    controller = h.Return(tilt(1.),0.)
    for i in range(1,20):
        controller.tick(tilt(1.-.02*i),i/10)
    with pytest.raises(RuntimeError,match='平移没有持续接近'):
        controller.tick(tilt(.6),2.)
