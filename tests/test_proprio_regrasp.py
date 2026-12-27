"""Observation whitelist, causal learning features and contact audit separation."""

import numpy as np
import pytest

from cooking.proprio_regrasp import LoadProxy, construct, history_features, proprio, sequence_features


def constant_model():
    return {"mean": np.zeros(51).tolist(), "scale": np.ones(51).tolist(),
            "weights": [(np.zeros((1, 51)).tolist(), [.55])]}


def test_only_proprioceptive_arrays_are_accepted():
    a = np.zeros((3, 4))
    x = proprio(a, a, a + .01, a + .02)
    assert x.shape == (3, 16)
    np.testing.assert_allclose(x[:, 8:12], .01)
    np.testing.assert_allclose(x[:, 12:], .02)
    with pytest.raises(TypeError):
        proprio(a, a, a, a, contact_force=np.ones(3))
    with pytest.raises(ValueError):
        proprio(a, a, a, np.full((3, 4), np.nan))


def test_training_and_online_histories_are_identical_and_causal():
    raw = np.random.default_rng(39).normal(size=(20, 3, 16))
    whole = sequence_features(raw)
    for i in range(len(raw)):
        np.testing.assert_array_equal(history_features(list(raw[:i + 1])), whole[i])
    raw[10:] += 1000
    np.testing.assert_array_equal(sequence_features(raw)[:10], whole[:10])


def test_independent_contact_audit_cannot_change_policy_or_physics():
    spec = {"height_mm": 52}
    a, ra = construct(spec, constant_model(), audit=lambda r: np.zeros(3))
    b, rb = construct(spec, constant_model(), audit=lambda r: np.full(3, 999.))
    for _ in range(3):
        a.task.tick()
        b.task.tick()
        np.testing.assert_array_equal(a.task.loads, [.55] * 3)
        np.testing.assert_array_equal(a.d.qpos, b.d.qpos)
        np.testing.assert_array_equal(a.targets, b.targets)
        np.testing.assert_array_equal(ra.raw[-1], rb.raw[-1])
    assert max(rb.reference[-1]) == 999 and max(ra.reference[-1]) == 0
    assert "fingertip_tactile_n" not in a.task.observe()
    with pytest.raises(AssertionError, match="must not call"):
        a.forces()
