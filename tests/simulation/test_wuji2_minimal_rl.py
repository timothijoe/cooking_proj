import numpy as np
import pytest

from twin_sim.wuji2_minimal_control import JointReplayController


def controller():
    c = JointReplayController(np.zeros((3, 27)), [0, 0, 1], np.arange(7, 19),
                              np.tile([-1., 1.], (27, 1)))
    c.reset(np.zeros(27))
    return c


def test_joint_only_observation_and_residual_mapping():
    c = controller()
    assert c.observation(np.zeros(27)).shape == (34,)
    command = c.advance(np.zeros(27), [1, -1, 0])
    np.testing.assert_allclose(command[7:11], [.002, 0, .004, .002])
    np.testing.assert_allclose(command[11:15], [-.002, 0, -.004, -.002])
    assert not command[:7].any()
    assert not command[15:].any()


@pytest.mark.parametrize('action', [[0, 1], [0, np.nan, 0], [0, np.inf, 0]])
def test_invalid_action_rejected(action):
    with pytest.raises(ValueError):
        controller().advance(np.zeros(27), action)


def test_tracking_timeout_holds_previous_command():
    c = controller()
    c.advance(np.zeros(27), [0, 0, 0])
    c.advance(np.zeros(27), [0, 0, 0])
    for _ in range(c.max_wait_steps):
        np.testing.assert_array_equal(c.advance(np.ones(27), [1, 1, 1]), np.zeros(27))
    assert c.fault == 'joint_tracking_timeout'
    assert not c.done


def test_reject_invalid_reference_and_joint_feedback():
    with pytest.raises(ValueError, match='contract'):
        JointReplayController(np.zeros((3, 26)), [0, 0, 1], np.arange(12),
                              np.tile([-1., 1.], (27, 1)))
    c = controller()
    with pytest.raises(ValueError, match='joint positions'):
        c.observation(np.full(27, np.nan))
    with pytest.raises(ValueError, match='joint positions'):
        c.advance(np.zeros(20), np.zeros(3))


def test_clipping_slew_and_completed_hold():
    c = controller()
    c.targets[:] = .5
    command = c.advance(np.zeros(27), [100, -100, 0])
    assert abs(command).max() <= c.slew_limit
    assert np.max(abs(c.filtered)) <= 1
    c.advance(command, [0, 0, 0])
    final = c.advance(c.command, [0, 0, 0])
    assert c.done
    np.testing.assert_array_equal(c.advance(final, [1, 1, 1]), final)


@pytest.fixture(scope='module')
def reference_path(tmp_path_factory):
    from robot_core.paths import asset_root
    if not (asset_root()/'wuji-description/hand2').exists():
        pytest.skip('requires official local Hand 2 assets')
    from twin_sim.wuji2_minimal_rl import generate_reference
    path = tmp_path_factory.mktemp('minimal-wuji2')/'reference.npz'
    generate_reference(path)
    return path


def test_reference_replay_without_online_teacher(reference_path):
    from twin_sim.wuji2_minimal_rl import MinimalWuji2Env
    env = MinimalWuji2Env(reference_path)
    obs, _ = env.reset(seed=0)
    assert obs.shape == (34,)
    def forbidden(*args, **kwargs):
        raise AssertionError('online teacher must not be used')
    env.skill.step = env.skill.request = env.skill._command = forbidden
    start = env.skill.data.time
    while True:
        obs, reward, term, trunc, info = env.step(np.zeros(3))
        assert np.isfinite(obs).all() and np.isfinite(reward)
        if term or trunc:
            break
    assert info['success'], info
    assert info['landing_error_mm'] < 3
    assert info['object_drift_mm'] < 5
    assert info['self_contact_n'] == info['helper_contact_n'] == 0
    assert env.skill.data.time > start+2
    with pytest.raises(RuntimeError):
        env.step(np.zeros(3))


def test_bundle_reload_and_contract_rejection(reference_path):
    import json
    from stable_baselines3 import PPO
    from twin_sim.wuji2_minimal_rl import MinimalWuji2Env, write_manifest, load_bundle
    env = MinimalWuji2Env(reference_path)
    policy = PPO('MlpPolicy', env, n_steps=16, batch_size=16, device='cpu', seed=1)
    folder = reference_path.parent
    policy.save(folder/'policy.zip')
    write_manifest(folder, env, 0)
    loaded, replay = load_bundle(folder)
    obs, _ = env.reset(seed=0)
    np.testing.assert_array_equal(policy.predict(obs, deterministic=True)[0],
                                  loaded.predict(obs, deterministic=True)[0])
    metadata = json.loads((folder/'manifest.json').read_text())
    metadata['dt'] = .1
    (folder/'manifest.json').write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='manifest'):
        load_bundle(folder)
    write_manifest(folder, env, 0)
    metadata = json.loads((folder/'manifest.json').read_text())
    metadata['reference_sha256'] = 'invalid'
    (folder/'manifest.json').write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='checksum'):
        load_bundle(folder)


def test_residual_changes_actual_physics_not_only_logs(reference_path):
    from twin_sim.wuji2_minimal_rl import MinimalWuji2Env
    env = MinimalWuji2Env(reference_path)
    positions = []
    for action in [np.zeros(3), np.array([1., 0., 0.])]:
        env.reset(seed=0)
        for _ in range(10):
            env.step(action)
        positions.append(env.skill.data.qpos[env.skill.qids].copy())
    assert np.max(abs(positions[1]-positions[0])) > .001


def test_gym_contract(reference_path):
    from stable_baselines3.common.env_checker import check_env
    from twin_sim.wuji2_minimal_rl import MinimalWuji2Env
    check_env(MinimalWuji2Env(reference_path), warn=True)
