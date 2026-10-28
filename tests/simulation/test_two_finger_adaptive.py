"""Physical acceptance of the separate two-finger reference controller."""
import numpy as np
import pytest

from twin_sim.regrasp_microskill import MicroSkillConfig
from twin_sim.two_finger_adaptive import AdaptiveTwoFingerWuji2


@pytest.mark.parametrize('repeats', [1, 3])
def test_two_finger_cycle_and_parked_ring(repeats):
    skill = AdaptiveTwoFingerWuji2(MicroSkillConfig(retreat_m=.010, support_repeats=repeats))
    assert [f.name for f in skill.fingers] == ['index_finger', 'middle_finger']
    assert skill.targets.shape == (2, 3)
    assert skill.load_target.shape == (2,)
    observation = skill.observation()
    assert observation['fingertip_position_world'].shape == (2, 3)
    assert observation['fingertip_tactile_n'].shape == (2,)
    assert 'potato_height_m' not in observation
    parked = np.r_[skill.hand.actuator_ids[:4], skill.hand.actuator_ids[12:]]
    parked_targets = skill.data.ctrl[parked].copy()
    assert skill.request('cycle') == 'ACCEPTED'
    for _ in range(1600):
        skill.step()
        np.testing.assert_array_equal(skill.data.ctrl[parked], parked_targets)
        if skill.phase in ('HOLD', 'FAULT'):
            break
    assert skill.phase == 'HOLD', skill.status()
    assert skill.reason == 'succeeded'
    assert skill.completed == 1
    assert skill.wrist_retreats == repeats
    phases = [e['phase'] for e in skill.events if e['phase'] != 'WRIST_RETREAT_DONE']
    assert phases == ['APPROACH', 'ESTABLISH_SUPPORT', 'SUPPORT_RETREAT',
                      'RELEASE_MOVE', 'RESEAT', 'SETTLE', 'HOLD']
    assert np.all(skill.loads() > .1)
    assert skill.max_drift < .005
    assert skill.max_object_rotation_deg < 2.
    assert np.max(np.abs(skill.landing_checks[-1]['error_mm'])) < 3.
    assert skill.peak_ring_object_contact_n == 0.
    assert skill.peak_helper_contact_n == 0.
    assert skill.peak_self_contact_n == 0.
    assert skill.peak_actuator_utilization <= 1.
    assert not skill.data.warning.number.any()
    assert np.isfinite(skill.data.qpos).all() and np.isfinite(skill.data.qvel).all()
    skill.reset()
    assert skill.phase == 'READY'
    assert len(skill.fingers) == len(skill.distal_contact_geoms) == 2
    assert skill.targets.shape == (2, 3)
    assert skill.load_target.shape == (2,)
    assert skill.max_object_rotation_deg == 0.


def test_missing_one_contact_channel_does_not_start_retreat():
    skill = AdaptiveTwoFingerWuji2()
    measured_loads = skill.loads
    skill.loads = lambda: np.array([measured_loads()[0], 0.])
    skill.request('missing-middle-feedback')
    for _ in range(1600):
        skill.step()
        if skill.phase == 'FAULT':
            break
    assert skill.phase == 'FAULT'
    assert skill.completed == skill.wrist_retreats == 0
    assert not any(e['phase'] == 'SUPPORT_RETREAT' for e in skill.events)
