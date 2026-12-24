"""Contact and timing checks for the optional M6Lite guard-following experiment."""

import itertools

import numpy as np
import pytest

from cooking.cutting.dual import HIGH
from cooking.cutting.guided import Guided750


def test_left_guard_sets_blade_pitch():
    robot = Guided750(12)
    phases = []
    for phase in robot.run(1):
        phases.append(phase)
        assert robot.clearance() >= 0.002
        if phase in ("SUPPORT_RETREAT", "RELEASE_MOVE", "RESEAT"):
            assert robot.d.site("edge").xpos[2] > HIGH - 0.001
            assert robot.guide_y() - robot.blade_y() > 0.006
            assert not robot.aligned and robot.contact_force == 0
        if phase == "CUT_DOWN":
            assert min(robot.task.loads) > 0.08
            assert robot.tracking and robot.aligned
    order = [
        key
        for key, _ in itertools.groupby(phases)
        if key in ("ALIGN", "SPLIT", "BACK_OFF", "RELEASE_MOVE")
    ]
    cut = ["ALIGN", "SPLIT", "BACK_OFF"]
    assert order == cut * 3 + ["RELEASE_MOVE"]
    assert phases[-1] == "HOLD" and len(robot.stocks) == 4
    guide = robot.guide_report()
    assert guide["regrasps"] == 1
    assert guide["peak_tip_drift_mm"] < 1
    assert np.allclose(
        [e["wrist_retreat_mm"] for e in robot.events], np.arange(1, 4) * 14 / 3, atol=0.25
    )
    assert np.allclose(guide["groups"][0]["reseat_y_mm"], 12, atol=2)
    assert np.max(np.ptp([e["pad_y_mm"] for e in robot.events], axis=0)) < 1
    assert 0 < guide["peak_normal_force_n"] <= 3
    assert guide["min_contact_above_edge_mm"] >= 8
    assert all(e["contact_fraction"] > 0.85 for e in robot.events)
    assert np.allclose(guide["guard_steps_mm"], 4, atol=0.6)
    assert np.allclose(guide["edge_steps_mm"], guide["guard_steps_mm"], atol=0.7)
    assert guide["max_material_error_mm"] < 0.5
    # Offset just the measured guard after the run. The lateral target must follow it.
    before = robot.target()
    robot.d.geom_xpos[robot.shield, 1] += 0.0007
    assert robot.target() == pytest.approx(before + 0.0007)


def test_reject_unsupported_stride():
    for stride in (11.9, 15.1, np.nan):
        with pytest.raises(ValueError):
            Guided750(stride)


def test_continuous_feed_follows_guard_until_reseat():
    robot = Guided750(continuous=True)
    phases = []
    follow = []
    for phase in robot.run(1):
        phases.append(phase)
        if phase == "FEED_GUARD":
            assert robot.aligned and robot.tracking
            assert robot.task.loads.min() > 0.08
            assert robot.d.site("edge").xpos[2] > 0.287
            follow.append(robot.guide_y() - robot.blade_y())
        if phase == "RELEASE_MOVE":
            assert not robot.aligned and not robot.tracking
            assert robot.d.site("edge").xpos[2] > HIGH - 0.001
            assert robot.guide_y() - robot.blade_y() > 0.006
            assert robot.contact_force == 0
    assert len(follow) == 160
    assert max(follow) < 0.001
    assert "BACK_OFF" not in phases
    sequence = [p for p, _ in itertools.groupby(phases)]
    cut = ["ALIGN", "CUT_DOWN", "SPLIT", "CUT_UP"]
    start = sequence.index("FOLLOW_GUARD")
    end = sequence.index("RELEASE_MOVE")
    assert sequence[start:end] == ["FOLLOW_GUARD"] + (cut + ["FEED_GUARD"]) * 2 + cut + ["LIFT_CLEAR"]
    guide = robot.guide_report()
    assert guide["peak_tip_drift_mm"] < 1
    assert [m["after_cut"] for m in guide["feed_moves"]] == [1, 2]
    for move in guide["feed_moves"]:
        assert move["duration_s"] < 1
        assert move["reverse_mm"] < 0.6
        assert 2 < move["advance_mm"] < 6
    assert all(e["contact_fraction"] > 0.85 for e in robot.events)
