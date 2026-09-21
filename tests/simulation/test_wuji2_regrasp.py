"""Real contact/dynamics acceptance of the mounted Hand 2 migration."""
import mujoco
import numpy as np
import pytest

from robot_core.paths import asset_root
from twin_sim.regrasp_microskill import MicroSkillConfig
from twin_sim.wuji2_regrasp import Wuji2RegraspSkill


pytestmark = pytest.mark.skipif(
    not (asset_root() / 'wuji-description/hand2').is_dir(),
    reason='requires local official Hand 2 assets',
)


@pytest.mark.parametrize('seed', [0, 100, 101, 102])
def test_mounted_hand_three_rounds_of_real_regrasp(seed):
    s = Wuji2RegraspSkill(MicroSkillConfig(seed=seed, randomize_shape=seed != 0, support_repeats=3))
    m, d = s.model, s.data
    assert m.nu == 27
    assert m.body('l_wrist').parentid[0] == m.body('l_mount').id
    assert m.body('l_mount').parentid[0] == m.body('left_hand_mount').id
    assert m.body('left_hand_mount').parentid[0] == m.body('left_link7').id
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'left_palm_link') == -1
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'right_link1') == -1
    assert np.all(s.loads() == 0)
    auxiliary = np.r_[s.hand.actuator_ids[:4], s.hand.actuator_ids[16:]]
    parked = d.ctrl[auxiliary].copy()
    # Both auxiliary fingers must be curled, not the old all-zero rest pose.
    assert np.all(parked[[2, 3, 6, 7]] > np.radians(20))
    for r in range(3):
        before = d.qpos.copy()
        assert s.request(str(r)) == 'ACCEPTED'
        np.testing.assert_array_equal(d.qpos, before)
        assert s.request(str(r)) == 'DUPLICATE'
        assert s.request('busy'+str(r)) == 'BUSY'
        start = d.time
        for _ in range(1600):
            s.step()
            np.testing.assert_array_equal(d.ctrl[auxiliary], parked)
            if s.phase in ('HOLD', 'FAULT'):
                break
        assert s.phase == 'HOLD', s.status()
        assert s.completed == r+1
        assert s.wrist_retreats == 3*(r+1)
        assert d.time > start
        assert np.max(np.abs(s.landing_checks[-1]['error_mm'])) < 3
        assert np.all(s.loads() > .1)
    for _ in range(100):
        s.step()
    assert s.phase == 'HOLD'
    assert s.max_drift < .005
    assert s.peak_helper_contact_n == 0
    assert s.peak_self_contact_n == 0
    assert s.peak_actuator_utilization <= 1.000001
    assert not d.warning.number.any()
    assert s.request('fourth') == 'WORKSPACE_LIMIT'


def test_cancel_and_missing_feedback_do_not_unlock_motion():
    s = Wuji2RegraspSkill()
    s.request('start')
    for _ in range(5):
        s.step()
    s.cancel()
    ctrl = s.data.ctrl.copy()
    s.step()
    assert s.phase == 'HOLD' and s.completed == 0
    np.testing.assert_array_equal(s.data.ctrl, ctrl)
    s.loads = lambda: np.zeros(3)
    s.request('resume')
    for _ in range(1000):
        s.step()
        if s.phase == 'FAULT':
            break
    assert s.phase == 'FAULT'
    assert not any(e['phase'] == 'SUPPORT_RETREAT' for e in s.events)
    clock = s.data.time
    s.step()
    assert s.data.time > clock
