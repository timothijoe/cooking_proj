import numpy as np

from twin_sim.single_hand_adaptive import AdaptiveSingleHandWuji2


def run_once(skill):
    assert skill.request('test') == 'ACCEPTED'
    for _ in range(1600):
        skill.step()
        if skill.phase in ('HOLD', 'FAULT'):
            break
    return skill


def test_observation_contract_and_three_stage_cycle():
    skill = AdaptiveSingleHandWuji2()
    model, data = skill.model, skill.data
    for finger in skill.fingers:
        middle = np.flatnonzero(model.geom_bodyid == model.body(f'l_{finger.name}_middle').id)[0]
        distal = np.flatnonzero(model.geom_bodyid == model.body(f'l_{finger.name}_distal').id)[0]
        # Forward is world -Y: both joints lead their own phalanx centers.
        assert data.geom_xpos[middle, 1] - data.xanchor[finger.pip, 1] > .001
        assert data.geom_xpos[distal, 1] - data.xanchor[finger.dip, 1] > .001
    run_once(skill)
    assert skill.phase == 'HOLD'
    assert skill.completed == 1
    assert skill.wrist_retreats == 1
    observation = skill.observation()
    assert set(('joint_position', 'joint_velocity', 'wrist_position_world',
                'wrist_quaternion_wxyz', 'fingertip_position_world',
                'fingertip_tactile_n', 'table_height_m',
                'retreat_direction_world')) <= observation.keys()
    assert 'potato_height_m' not in observation
    assert np.allclose(observation['retreat_direction_world'], [0, 1, 0])
    phases = [event['phase'] for event in skill.events]
    assert phases.index('APPROACH') < phases.index('ESTABLISH_SUPPORT')
    assert phases.index('SUPPORT_RETREAT') < phases.index('RELEASE_MOVE')
    assert phases.index('RELEASE_MOVE') < phases.index('RESEAT')
    assert skill.max_drift < .005


def test_configured_backward_direction_is_observed():
    skill = run_once(AdaptiveSingleHandWuji2(retreat_direction=(0, -1, 0)))
    assert skill.phase == 'HOLD'
    assert np.allclose(skill.observation()['retreat_direction_world'], [0, -1, 0])
