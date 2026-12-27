"""The goal is immutable; bounded compensation must not integrate into an obstacle."""

import numpy as np
import pytest

from cooking.mit_contact import Profile, Sample, mit_torque
from cooking.mit_contact_bench import Bench
from cooking.mit_tracking import FreeTrackingModel, TrackingController, TrackingSettings


def controller(compensate=True, settings=None):
    p = Profile(settle_s=.01)
    # Known free-space gravity/friction tracking offset along the motion.
    coeff = np.zeros((3, 4))
    coeff[0] = .02 * p.unit
    model = FreeTrackingModel(p.signature, [0.] * 4, coeff.tolist(), .012, .004, .001)
    return TrackingController(p, model, settings, compensate=compensate)


def feedback(c, t, *, obstruction=0., limited=False, valid=True):
    free_error = .02 * c.p.unit - c.feedforward / np.array(c.p.kp)
    return Sample(t, c.target - free_error - obstruction * c.p.unit, np.zeros(4),
                  c.target.copy(), c.velocity.copy(), valid=valid, limited=limited)


def test_feedforward_is_bounded_and_slew_limited():
    c = controller()
    for i in range(600):
        before = c.feedforward.copy()
        c.update(feedback(c, i * .005), before)
        assert np.max(np.abs(c.feedforward)) <= c.settings.integral_limit_nm
        assert np.max(np.abs(c.feedforward - before)) <= c.settings.integral_slew_nm_s * .005 + 1e-12
    assert np.linalg.norm(c.feedforward) > 0


def test_known_feedforward_does_not_hide_obstruction_and_stop_is_latched():
    c = controller()
    for i in range(100):
        c.update(feedback(c, i * .005), c.feedforward.copy())
    old_target, old_ff, original_goal = c.target.copy(), c.feedforward.copy(), c.original_goal.copy()
    for i in range(100, 120):
        out = c.update(feedback(c, i * .005, obstruction=.03), c.feedforward.copy())
    assert out["stage"] == "BLOCKED"
    np.testing.assert_array_equal(c.target, old_target)
    np.testing.assert_array_equal(c.feedforward, old_ff)
    np.testing.assert_array_equal(c.original_goal, original_goal)
    # Removing the obstacle cannot silently restart a stopped trial.
    c.update(feedback(c, .6), c.feedforward.copy())
    assert c.stage == "BLOCKED" and c.completed_time is None


def test_no_compensation_cannot_claim_complete_by_changing_goal():
    c = controller(compensate=False, settings=TrackingSettings(timeout_s=3.))
    goal = c.original_goal.copy()
    for i in range(610):
        c.update(feedback(c, i * .005), c.feedforward.copy())
    assert c.stage == "INCOMPLETE"
    np.testing.assert_array_equal(goal, c.original_goal)
    assert c.completed_time is None and not c.feedforward.any()


def test_complete_requires_all_joint_errors_and_velocity_to_settle():
    c = controller()
    c.start = c.last = 0.
    c.distance = c.p.travel_rad
    c.target = c.original_goal.copy()
    c.stage = "FINISH"
    for i in range(1, 55):
        s = Sample(i * .005, c.original_goal.copy(), np.array([0, .03, 0, 0]),
                   c.target.copy(), np.zeros(4))
        c.update(s, c.feedforward.copy())
    assert c.stage != "COMPLETE"
    for i in range(55, 100):
        s = Sample(i * .005, c.original_goal.copy(), np.zeros(4), c.target.copy(), np.zeros(4))
        c.update(s, c.feedforward.copy())
    assert c.stage == "COMPLETE"


@pytest.mark.parametrize("failure", ["limited", "invalid", "gap", "duplicate"])
def test_invalid_feedback_freezes_compensation(failure):
    c = controller()
    c.update(feedback(c, 0), c.feedforward.copy())
    s = feedback(c, .005)
    if failure == "limited": s.limited = True
    if failure == "invalid": s.valid = False
    if failure == "gap": s.time_s = .1
    if failure == "duplicate": s.time_s = 0
    c.update(s, c.feedforward.copy())
    assert c.stage == "FAULT" and not c.feedforward.any()


def test_mujoco_uses_feedforward_inside_mit_total_torque_limit():
    p = Profile()
    b = Bench(p)
    for ff in (np.array([.01, -.01, .005, 0]), np.full(4, .2)):
        s, tau, _ = b.tick(b.origin, np.zeros(4), ff)
        np.testing.assert_allclose(tau, mit_torque(p, s, ff), atol=1e-10)
        assert np.max(np.abs(tau)) <= max(p.effort_limit) + 1e-12
