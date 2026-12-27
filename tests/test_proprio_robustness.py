"""Verify that hidden plant errors cannot silently become perfect compensation."""

from copy import deepcopy
import json

import mujoco as mj
import numpy as np

from cooking.assets import OUTPUTS
from cooking.proprio_cutting41 import OptimizedCut
from cooking.proprio_regrasp import read
from cooking.proprio_robustness import DynamicsMismatch, ErrorSpec, detection_metrics
from cooking.scene import compile_scene


def make_robot():
    return OptimizedCut(read(OUTPUTS / "ppo35/actor5.json"), None)


def test_nominal_model_bias_matches_plant_and_ignores_contact_truth():
    r = make_robot()
    error = DynamicsMismatch(r, ErrorSpec())
    for speed in (0., .2, -.4):
        r.d.qvel[r.hand.v] = speed
        mj.mj_forward(r.m, r.d)
        error.update_bias()
        np.testing.assert_array_equal(error.bias, r.d.qfrc_bias[error.v])
        r.d.qfrc_constraint[:] = 12345.
        saved = error.bias.copy()
        error.update_bias()
        np.testing.assert_array_equal(error.bias, saved)


def test_mass_and_friction_survive_recompile_but_nominal_model_stays_frozen():
    r = make_robot()
    spec = ErrorSpec("test", friction_nm=.003, viscous_nm_s_rad=.002, mass_scale=1.2)
    error = DynamicsMismatch(r, spec)
    np.testing.assert_allclose(r.m.body_mass[error.bodies], error.nominal.body_mass[error.bodies] * 1.2)
    np.testing.assert_allclose(r.m.dof_frictionloss[error.hand_v], .003)
    assert not np.allclose(error.bias[error.u], r.d.qfrc_bias[error.v][error.u], atol=1e-7)
    r.m = compile_scene(deepcopy(r.root))
    error.verify_plant()
    np.testing.assert_allclose(error.nominal.dof_frictionloss[error.hand_v], 0.)


def test_compensation_gain_and_offset_do_not_modify_physical_mass():
    r = make_robot()
    original = r.m.body_mass.copy()
    error = DynamicsMismatch(r, ErrorSpec("test", compensation_scale=.8, flex_bias_nm=.003))
    expected = error.nd.qfrc_bias[error.v].copy()
    expected[error.u] *= .8
    expected[error.flex_u] += .003
    np.testing.assert_array_equal(error.bias, expected)
    np.testing.assert_array_equal(r.m.body_mass, original)


def test_phantom_metrics_measure_duration_without_counting_gray_band_as_empty():
    reference = np.zeros((10, 3))
    estimated = np.zeros((10, 3))
    estimated[:5, 0] = .5
    reference[5:, 1] = .04
    result = detection_metrics(reference, estimated)
    assert result["empty_samples"] == 25
    assert result["false_positive_rate"] == .2
    assert result["false_support_rate"] == .2
    assert result["longest_phantom_ms"] == 50
    assert result["phantom_runs_at_least_50ms"] == 1
    assert result["false_negative_rate"] is None
    json.dumps(result, allow_nan=False)
