"""Only the left hand transfer is changed by the optional finger profile."""

import json

import numpy as np
import pytest

from cooking.assets import PROJECT
from cooking.hand_speed import horizontal
from cooking.regrasp import FingerTransfer, Regrasp


def test_measured_motion_uses_actual_travel_and_time():
    result = horizontal(np.array([-3.0, -1.0, 1.0, 3.0, 5.0, 7.0]), np.arange(6) * 0.02)
    assert result["central_ms"] == pytest.approx(80)
    assert result["peak_y_mm_s"] == pytest.approx(100)
    assert result["travel_mm"] == pytest.approx(10)
    with pytest.raises(ValueError):
        horizontal(np.ones(4), np.arange(4) * 0.01)


def test_transfer_profile_controls_only_left_hand_after_retreat():
    profile = FingerTransfer(**json.loads((PROJECT / "manifests/hand31.json").read_text()))
    assert profile.steps == 14
    with pytest.raises(ValueError):
        FingerTransfer(0, 30, 100, 11, 1.5)
    with pytest.raises(ValueError):
        FingerTransfer(15, 110, 30, 11, 1.5)
    assert not hasattr(profile, "period_steps")


def test_regrasp_still_checks_unloaded_fingers():
    # A mid-transfer tactile signal must still stop the faster profile.
    from types import SimpleNamespace

    t = Regrasp.__new__(Regrasp)
    t.transfer_profile = FingerTransfer(14, 29.5, 94.5, 11, 1.5)
    t.retreat = 0.014
    t.stride = 0.01355
    t.segments = 1
    t.pos = np.zeros(3)
    t.tips = np.zeros((3, 3))
    t.r = SimpleNamespace(
        d=SimpleNamespace(site_xpos=np.zeros((3, 3))), tips=[0, 1, 2], profile_angles=lambda: np.zeros(3)
    )
    t.hold_xy = lambda anchor: None
    t.regulate = lambda: None
    t.plan = lambda: t.tips.copy()

    def tick(targets=None):
        t.loads = np.array([0.0, 0.06, 0.0])

    t.tick = tick
    motion = t.move(segment_steps=(1,))
    assert next(motion) == "SUPPORT_RETREAT"
    assert [next(motion) for _ in range(5)] == ["RELEASE_MOVE"] * 5
    with pytest.raises(RuntimeError, match="Fingers still loaded"):
        next(motion)
