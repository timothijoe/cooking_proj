"""Static reference only. Run without SDK, device files or ROS."""
import numpy as np
import pytest

from cooking.real.poses import STANDARD_RIGHT, right_standard


def test_recorded_reference():
    ref = right_standard()
    assert ref['id'] == STANDARD_RIGHT == 'flat_hover_01'
    assert ref['arm'] == 'B' and ref['frame'] == 'sdk_base' and ref['pose_unit'] == 'mm'
    assert len(ref['q_deg']) == len(ref['arm_joint_names']) == 7
    h = ref['right_hand']
    assert len(h['q_rad']) == len(set(h['joint_names'])) == 20
    assert np.isfinite(ref['q_deg'] + h['q_rad']).all()
    t = np.asarray(ref['tcp_pose'])
    np.testing.assert_allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-6)
    assert np.linalg.det(t[:3,:3]) == pytest.approx(1.)
    assert np.rad2deg(np.arccos(t[1,0])) == pytest.approx(ref['tilt_deg'])


@pytest.mark.parametrize('dz', [-20., -10., 10., 20.])
def test_height_is_independent(dz):
    start, alt = right_standard(), right_standard(dz)
    assert 'q_deg' not in alt and alt['reference_q_deg'] == start['q_deg']
    assert alt['right_hand'] == start['right_hand']
    diff = np.array(alt['tcp_pose']) - start['tcp_pose']
    expected = np.zeros((4,4))
    expected[1,3] = dz
    np.testing.assert_allclose(diff, expected, atol=1e-12)
    assert right_standard() == start


@pytest.mark.parametrize('dz', [np.nan, np.inf, -np.inf])
def test_bad_offset(dz):
    with pytest.raises(ValueError):
        right_standard(dz)
