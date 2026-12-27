"""The new full-cutting observation channels cannot read true contact force."""

from types import SimpleNamespace as NS

import numpy as np
import pytest

from cooking.proprio_cutting import GuardProxy, ProprioCut, Recorder, observations


def fake_robot():
    return NS(hand=NS(q=np.arange(20), v=np.arange(20), u=np.arange(20)),
              right=NS(q=np.arange(20, 27), v=np.arange(20, 27), u=np.arange(20, 27)),
              d=NS(qpos=np.arange(27) * .01, qvel=np.zeros(27), ctrl=np.arange(27) * .01 + .02, time=.01),
              targets=np.arange(27) * .01 + .01)


def test_observations_are_only_robot_joint_and_command_arrays():
    r = fake_robot()
    hand, guard = observations(r)
    assert hand.shape == (3, 16) and guard.shape == (44,)
    r.contact_force = 999
    r.task = NS(loads=np.full(3, 999))
    r.d.contact = ["forbidden simulator truth"]
    h2, g2 = observations(r)
    np.testing.assert_array_equal(hand, h2)
    np.testing.assert_array_equal(guard, g2)


def test_audit_labels_do_not_change_recorded_policy_observations():
    r = fake_robot()
    a, b = Recorder(r), Recorder(r)
    estimate = np.array([.5, .5, .5, .2])
    a.record_step(np.zeros(4), estimate)
    b.record_step(np.full(4, 999.), estimate)
    np.testing.assert_array_equal(a.raw, b.raw)
    np.testing.assert_array_equal(a.guard_raw, b.guard_raw)
    np.testing.assert_array_equal(a.estimates, b.estimates)


def test_guard_proxy_uses_causal_history_and_thresholds_tiny_outputs():
    model = {"mean": [0.] * 132, "scale": [1.] * 132,
             "weights": [(np.zeros((1, 132)).tolist(), [.02])]}
    proxy = GuardProxy(model)
    assert proxy.observe(np.zeros(44)) == 0
    model["weights"][0][1][0] = .5
    proxy = GuardProxy(model)
    assert proxy.observe(np.zeros(44)) == .5


def test_student_old_true_contact_helper_is_forbidden():
    with pytest.raises(AssertionError, match="contact-returning"):
        ProprioCut.__new__(ProprioCut).forces()
