"""Regression checks for the experimental timing-only profile."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.assets import PROJECT
from cooking.coupled import Coupled
from cooking.cutting.dual import HIGH
from cooking.cutting.guided import Guided750
from cooking.touch import configure_timing


def test_fast_timing_changes_duration_only():
    profile = json.loads((PROJECT / "manifests/tempo30.json").read_text())
    old = {"up": 40, "transfer_steps": 50, "actor": ["frozen"], "landing_mm": 0.8}
    new = configure_timing(old, profile)
    assert old["up"] == 40 and old["transfer_steps"] == 50
    assert new["actor"] == old["actor"] and new["landing_mm"] == old["landing_mm"]
    assert new["transfer_steps"] == 23
    for invalid in ({"transfer_steps": 2.5}, {"actor": []}, {"landing_mm": 1}):
        with pytest.raises(ValueError):
            configure_timing(old, invalid)


def test_target_cadence_includes_lift_tail_and_mandatory_alignment():
    p = json.loads((PROJECT / "manifests/tempo30.json").read_text())
    r = Coupled.__new__(Coupled)
    r.policy = {**p, "hold": 10}
    r.period_steps = p["period_steps"] + 10
    r.overlap = p["overlap"]
    r.window_step = p["window_step"]
    r.events = []
    assert r.segment_steps() == (80, 111, 111)
    r.d = SimpleNamespace(time=1.15)
    r.events = [{"time_s": 0.0}]
    assert r.segment_steps()[0] == 38
    r.policy["window"] = 104
    with pytest.raises(ValueError, match="window"):
        r.segment_steps()


def test_park_requires_both_height_and_side_clearance():
    robot = Guided750.__new__(Guided750)
    edge = np.array([0.0, 0.0, HIGH - 0.0013])
    robot.d = SimpleNamespace(site=lambda _: SimpleNamespace(xpos=edge))
    robot.guide_y = lambda: 0.007
    robot.blade_y = lambda: 0
    assert not robot.parked()
    edge[2] = HIGH
    assert robot.parked()
    robot.blade_y = lambda: 0.002
    assert not robot.parked()


def test_fast_knife_motion_and_clearance(monkeypatch):
    from cooking.cutting.guided import HOVER
    from cooking.learning import Student
    from cooking.scene import TABLE

    profile = json.loads((PROJECT / "manifests/tempo34.json").read_text())
    reference = {"curve_net": [], "feed_net": [], "extra": 0.045, "landing_mm": 0.8}

    def initialize(r, policy):
        r.policy = policy
        r.period_steps = policy["period_steps"]
        r.events = []

    monkeypatch.setattr(Student, "__init__", initialize)
    robot = Coupled(configure_timing(reference, profile))
    robot.progress = lambda u: u * u * (3 - 2 * u)
    robot.period_steps += 10
    assert robot.segment_steps() == (80, 93, 93)
    descent = np.array(list(robot.heights(True)))
    assert len(descent) == 59 and np.all(np.diff(descent) <= 0)
    np.testing.assert_allclose(descent[-6:], TABLE + 0.00015)
    robot.events = [{}]
    robot.world = lambda: SimpleNamespace(vertices=np.array([[0.0, 0.0, 0.282]]))
    lift = list(robot.heights(False))
    assert len(lift) == 19 and lift[-1] > robot.feed_floor
    tail = [robot.feed_height() for _ in range(robot.window)]
    assert np.all(np.diff(lift + tail) > 0)
    assert tail[-1] == HOVER
    robot.events = [{}] * 3
    assert len(list(robot.heights(False))) == 20
    for invalid in [{"ramp_pct": 51}, {"ramp_pct": 0}, {"descent_mix_pct": 105}, {"lift_mix_pct": -1}]:
        with pytest.raises(ValueError):
            Coupled({**reference, **profile, **invalid})


def test_velocity_profile_keeps_the_learned_endpoints():
    from cooking.coupled import blend_progress

    for ramp in (0.15, 0.20, 0.5):
        for mix in (0.0, 0.7, 1.0):
            y = np.array(
                [blend_progress(x, x * x * (3 - 2 * x), ramp, mix) for x in np.linspace(0, 1, 301)]
            )
            assert y[0] == 0 and y[-1] == 1 and np.all(np.diff(y) > 0)
            np.testing.assert_allclose(y + y[::-1], 1)
