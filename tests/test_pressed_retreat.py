"""A quicker loaded motion changes neither the hand anchors nor the cut clock."""

from types import SimpleNamespace

import numpy as np
import pytest

from cooking.regrasp import Regrasp


def support_samples(active):
    task = Regrasp.__new__(Regrasp)
    task.transfer_profile = None
    task.segments = 3
    task.retreat = 0.014
    task.stride = 0.01355
    task.pos = np.zeros(3)
    task.tips = np.zeros((3, 3))
    task.r = SimpleNamespace(d=SimpleNamespace(site_xpos=np.zeros((3, 3))), tips=[0, 1, 2])
    updates = []
    task.regulate = lambda: updates.append(1)
    task.tick = lambda: None
    motion = task.move(
        segment_steps=(80, 111, 111), second_segment_extra=0.045, loaded_retreat_steps=active
    )
    data = []
    for _ in range(302):
        assert next(motion) == "SUPPORT_RETREAT"
        data.append([*task.pos, task.curl])
    assert len(updates) == 302
    return np.asarray(data)


def test_only_second_and_third_retreat_accelerate_while_loaded():
    original = support_samples(None)
    fast = support_samples(54)
    np.testing.assert_array_equal(original[:80], fast[:80])
    for start in (80, 191):
        assert np.all(np.diff(fast[start : start + 54, 1]) > 0)
        assert fast[start + 26, 1] > original[start + 26, 1]
        assert np.all(fast[start + 53 : start + 111] == original[start + 110])


@pytest.mark.parametrize("active", [0, 112, 2.5])
def test_invalid_retreat_duration(active):
    with pytest.raises(ValueError, match="Loaded retreat"):
        support_samples(active)


def test_shorter_loaded_motion_preserves_endpoints_and_first_retreat():
    before = support_samples(54)
    after = support_samples(36)
    np.testing.assert_array_equal(after[:80], before[:80])
    for start in (80, 191):
        assert after[start + 17, 1] > before[start + 17, 1]
        assert np.all(after[start + 35 : start + 111] == before[start + 110])


def test_lateral_limit_leaves_vertical_command_and_direction_unchanged():
    from cooking.cutting.guided import Guided750

    arm = Guided750.__new__(Guided750)
    arm.y = 0.0
    arm.q = None
    arm.feed_height = lambda: 0.288
    arm.feed_delta = lambda: 0.001
    arm.solve = lambda y, z, seed: (y, z)
    arm.command = lambda right: None
    arm.follow_retreat()
    assert arm.q == pytest.approx((0.0001, 0.288))
    arm.y = 0.0
    arm.follow_limit_mm_s = 18.5
    arm.follow_retreat()
    assert arm.q == pytest.approx((0.000185, 0.288))
    arm.feed_delta = lambda: -0.001
    arm.follow_retreat()
    assert arm.q == pytest.approx((0.000185, 0.288))


def test_fast_lateral_tracking_requires_a_bounded_loaded_motion():
    from cooking.coupled import rollout

    for steps, limit in ((None, 18.5), (36, float("nan")), (36, 0), (36, 31)):
        with pytest.raises(ValueError, match="follow limit"):
            rollout({}, loaded_retreat_steps=steps, follow_limit_mm_s=limit)
