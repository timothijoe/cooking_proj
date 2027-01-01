"""Offline guard and handover checks; no devices or recorded trials needed."""

import numpy as np
import pytest

pytest.importorskip("scipy")
from tools.potato_cut import HIGH, N, check_frame


def loads(*values):
    return np.tile(np.array(values, float), (N, 1))


@pytest.mark.parametrize("phase,f", [("index", (0, 0.2, 0.2, 0)), ("pair", (0.2, 0, 0, 0))])
def test_handoff_requires_each_support_sample(phase, f):
    force = loads(*f)
    check_frame(phase, 50, force, 7, HIGH)
    force[3, :3] = 0
    with pytest.raises(ValueError, match="Support lost"):
        check_frame(phase, 50, force, 7, HIGH)


@pytest.mark.parametrize(
    "phase,values,gap,height,message",
    [
        ("index", (0, 0.2, 0.2, 0), 7, HIGH - 1, "not clear"),
        ("pair", (0.2, 0, 0, 0.02), 7, HIGH, "not clear"),
        ("index", (0.1, 0.2, 0.2, 0), 7, HIGH, "dragged"),
        ("pair", (0.1, 0, 0.1, 0), 7, HIGH, "dragged"),
        ("down", (0.1, 0, 0.2, 0.2), 7, 18, "Support lost"),
        ("down", (0.2, 0.2, 0.2, 0), 7, 18, "missed"),
        ("down", (0.2, 0.2, 0.2, 3.1), 7, 18, "Excess"),
        ("down", (0.2, 0.2, 0.2, 0.1), 1.9, 18, "clearance"),
    ],
)
def test_interlocks(phase, values, gap, height, message):
    with pytest.raises(ValueError, match=message):
        check_frame(phase, 50, loads(*values), gap, height)


def test_contact_starts_before_food():
    check_frame("down", 0.1, loads(0.1, 0.1, 0.1, 0), 5, 100)
    check_frame("down", 0.8, loads(0.1, 0.1, 0.1, 0.2), 5, 12)


def test_missing_force_is_not_support():
    with pytest.raises(ValueError, match="Non-finite"):
        check_frame("pair", 50, loads(np.nan, 0, 0, 0), 7, HIGH)


@pytest.mark.parametrize("pitch", [2.5, 5.0])
def test_stagger_keeps_two_world_anchors(pitch):
    from tools.potato_cut import stagger

    previous = stagger(-1, pitch)
    for step, moving in enumerate([2, 0, 1, 2, 0]):
        current = (step + 1) * pitch + stagger(step, pitch)
        np.testing.assert_allclose(current - previous, np.eye(3)[moving] * 3 * pitch)
        previous = current


@pytest.mark.parametrize("phase,moving", [("index", 0), ("middle", 1), ("ring", 2)])
def test_one_finger_requires_other_two(phase, moving):
    force = loads(0.15, 0.15, 0.15, 0)
    force[:, moving] = 0
    check_frame(phase, 50, force, 7, HIGH)
    for i in range(3):
        if i == moving:
            continue
        lost = force.copy()
        lost[0, i] = 0
        with pytest.raises(ValueError, match="Support lost"):
            check_frame(phase, 50, lost, 7, HIGH)
    force[2, moving] = 0.08
    with pytest.raises(ValueError, match="dragged"):
        check_frame(phase, 50, force, 7, HIGH)


def test_quick_pair_timing_and_stroke():
    from tools.potato_cut import quick_strokes, STEP

    strokes = list(quick_strokes())
    assert len(strokes) * STEP == pytest.approx(0.44)
    assert [row[0] for row in strokes] == [1] * 44 + [2] * 44
    assert np.all(np.diff([row[2] for row in strokes]) >= 0)
    for half in [1, 2]:
        phase = [row[1] for row in strokes if row[0] == half]
        assert np.all(np.diff(phase) >= 0)
        assert phase[8] == 20 and phase[21] == 80 and phase[-1] == 100
        assert strokes[44 * half - 1][2] == pytest.approx(2.5 * half)


def test_outer_lifts_together_over_middle_support():
    f = loads(0, 0.15, 0, 0)
    check_frame("outer", 50, f, 7, HIGH)
    for digit in (0, 2):
        drag = f.copy()
        drag[1, digit] = 0.02
        with pytest.raises(ValueError, match="dragged"):
            check_frame("outer", 50, drag, 7, HIGH)
    f[5, 1] = 0.07
    with pytest.raises(ValueError, match="Support lost"):
        check_frame("outer", 50, f, 7, HIGH)


@pytest.mark.parametrize("group", ["index", "outer"])
def test_overlap_keeps_all_lift_samples_and_last_lift(group):
    from tools.potato_cut import COUNT, UP_TICKS, lift_schedule

    up = [(0, "up", i / UP_TICKS) for i in range(1, UP_TICKS + 1)]
    swap = [(1, group, i) for i in range(44)]
    last = [(COUNT - 1, "up", row[2]) for row in up]
    plan = up + swap + last
    assert list(lift_schedule(plan, 0)) == [(row, 0) for row in plan]
    merged = list(lift_schedule(plan, 120))
    assert len(merged) == len(plan) - 24
    assert [row for row, progress in merged if progress] == swap[:24]
    assert [progress or row[2] for row, progress in merged[:UP_TICKS]] == [row[2] for row in up]
    assert merged[-UP_TICKS:] == [(row, 0) for row in last]


@pytest.mark.parametrize("duration", [-5, 121, 150])
def test_reject_invalid_overlap(duration):
    from tools.potato_cut import lift_schedule

    with pytest.raises(ValueError, match="Overlap"):
        list(lift_schedule([], duration))


def test_overlap_requires_clearance_and_unloaded_panel():
    f = loads(0, 0.2, 0, 0)
    check_frame("outer", 50, f, 7, 82, lifting=True)
    for phase, height, lifting in [("outer", 82, False), ("outer", 69, True), ("middle", 82, True)]:
        with pytest.raises(ValueError, match="not clear"):
            check_frame(
                phase, 50, f if phase == "outer" else loads(0.2, 0, 0.2, 0), 7, height, lifting=lifting
            )
    f[4, 3] = 0.02
    with pytest.raises(ValueError, match="not clear"):
        check_frame("outer", 50, f, 7, 82, lifting=True)
