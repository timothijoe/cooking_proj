"""Empty calibration must use motion evidence, not hidden condition parameters."""

import numpy as np

from cooking.assets import CUTTING
from cooking.proprio_calibration import fit_calibration, collect_empty_calibration
from cooking.proprio_regrasp import read
from cooking.proprio_robustness import robot_class, ErrorSpec, HAND, GUARD


def test_empty_fit_identifies_load_terms_from_command_and_encoder_arrays():
    rng = np.random.default_rng(43)
    velocity = rng.uniform(-.6, .6, (600, 4))
    basis = rng.normal(0, .02, (600, 4))
    inverse = rng.normal(0, .01, (600, 4))
    friction = np.array([.001, .003, .006, .01])
    viscous = np.array([.001, .002, .003, .004])
    torque = inverse + .2 * basis + friction * np.sign(velocity) + viscous * velocity
    result = fit_calibration(inverse, basis, torque, velocity)
    np.testing.assert_allclose(result['mass_delta'], .2, atol=1e-5)
    np.testing.assert_allclose(result['friction_nm'], friction, atol=1e-5)
    np.testing.assert_allclose(result['viscous_nm_s_rad'], viscous, atol=1e-5)
    assert not result['uses_contact_labels'] and not result['uses_plant_parameters']


def test_calibration_rejects_unexcited_joint_data():
    import pytest
    zeros = np.zeros((100, 4))
    with pytest.raises(ValueError, match='excitation'):
        fit_calibration(zeros, zeros, zeros, zeros)


def test_empty_fixture_preserves_task_state_and_matches_nominal_dynamics():
    r = robot_class('legacy', ErrorSpec())(read(CUTTING / 'ppo35/actor5.json'), None)
    r.attach(read(HAND), read(GUARD))
    m, d = r.m, r.d
    q, v, targets, bias = d.qpos.copy(), d.qvel.copy(), r.targets.copy(), r.bias_compensation().copy()
    result, raw = collect_empty_calibration(r, duration=2.)
    assert r.m is m and r.d is d
    for a, b in [(q, d.qpos), (v, d.qvel), (targets, r.targets), (bias, r.bias_compensation())]:
        np.testing.assert_array_equal(a, b)
    assert abs(result['mass_delta']) < 1e-5
    assert result['held_out_torque_rmse_nm'] < 1e-8
    assert set(raw) == {'nominal_inverse_nm', 'mass_basis_nm', 'commanded_torque_nm', 'velocity_rad_s'}


def test_load_observer_does_not_overwrite_existing_policy_residual(tmp_path):
    from cooking.proprio_calibrated43 import calibrated_class
    from cooking.proprio_regrasp import write
    path = tmp_path / 'empty.json'
    write(path, {'mass_delta': 0., 'friction_nm': [0.] * 20, 'viscous_nm_s_rad': [0.] * 20})
    cls = calibrated_class('legacy', ErrorSpec())
    cls.calibration_path = path
    r = cls(read(CUTTING / 'ppo35/actor5.json'), None)
    r.attach(None, read(GUARD))
    r.residual = .37  # Existing Coupled policy owns this scalar field.
    r.before_step()
    r.after_physics_step()
    assert r.residual == .37
    assert len(r.load_observer.samples) == 1
