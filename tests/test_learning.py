"""Learning pipeline invariants independent of the optional model files."""

import numpy as np
import pytest

from cooking.learning import Student, clone, improve, reward, stats, summarize


def test_clone_from_commands_reserves_last_group(tmp_path):
    feed, paths = [], []
    for k in range(9):
        # A different duration, curve and feed gain than the 750 demonstrator.
        for phase, steps, sign, origin in (("CUT_DOWN", 60, -1, 0.29), ("CUT_UP", 50, 1, 0.24)):
            for u in np.arange(1, steps + 1) / steps:
                paths.append((k, phase, origin + sign * 0.05 * (2.5 * u * u - 1.5 * u**3)))
            if sign < 0:
                paths.extend([(k, phase, 0.24)] * 5)
        if k % 3:
            paths.append((k, "FEED_GUARD", 0.014 * (0.7 if k % 3 == 1 else 1.0)))
            for x, y in [(20, 3), (5, -2), (25, -1), (170, 8)]:
                label = min(100, 0.7 * x + 0.4 * y + 30) if k < 6 else 0
                feed.append([k, 0, x * 1e-6, y * 1e-6, label * 1e-6])
    cut, phase, command = zip(*paths)
    path = tmp_path / "expert.npz"
    np.savez(path, cut=cut, phase=phase, command_m=command, feed=feed)
    policy, metrics = clone(path)
    assert policy["feed"] == [0.7, 0.4, 30.0]
    assert policy["curve"] == [2.5, -1.5]
    assert (policy["down"], policy["hold"], policy["up"]) == (60, 5, 50)
    assert policy["extra"] == pytest.approx(0.7 - 2 / 3)
    assert metrics["feed_mae_um"] > 0
    with pytest.raises(ValueError):
        Student({**policy, "curve": [5, -4]})


REFERENCE = {
    "success": True,
    "cuts": 9,
    "seconds": 42.0,
    "contact": 0.97,
    "max_reverse_mm": 0.02,
    "mae_mm": 0.25,
    "max_error_mm": 0.50,
    "transfer_mae_mm": 0.2,
    "interval_range_s": 0.0,
    "max_beat_error_s": 0.0,
}


def test_reinforce_updates_from_nine_cut_return():
    def simulate(policies):
        return [{**REFERENCE, "seconds": p["period_steps"] / 10} for p in policies]

    history = improve({"down": 95, "up": 75, "extra": 0.05}, simulate, iterations=2)
    assert history[1]["probs"][0][0] > history[0]["probs"][0][0]
    assert reward({"success": False}) == -6
    assert reward({**REFERENCE, "cuts": 3}) == -6


def test_timing_and_error_across_regrasp():
    report = {
        "events": [{"time_s": i * 3.75} for i in range(9)],
        "duration_s": 39,
        "guide": {
            "pitch_mm": 4.25,
            "material_steps_mm": [4.25] * 8,
            "contact_fraction": 0.96,
            "peak_tip_drift_mm": 0.5,
            "feed_moves": [{"reverse_mm": 0.01}] * 6,
        },
        "policy": {"period_steps": 375},
    }
    perfect = stats(report)
    assert perfect["transfer_mae_mm"] == 0 and perfect["interval_range_s"] == 0
    report["guide"]["material_steps_mm"][0] = 4.75
    inside = stats(report)
    report["guide"]["material_steps_mm"][0] = 4.25
    report["guide"]["material_steps_mm"][2] = 4.75
    cross = stats(report)
    assert cross["transfer_mae_mm"] == 0.25
    assert reward(perfect) > reward(inside) > reward(cross)
    report["events"][3]["time_s"] += 0.30
    late = stats(report)
    assert late["interval_range_s"] == 0.60
    assert late["max_beat_error_s"] == 0.30
    assert reward(late) < reward(cross)
    assert reward({**cross, "seconds": 36}) < reward(perfect)


def test_fast_but_less_accurate_or_irregular_policy_is_not_selected():
    ref = REFERENCE
    bc, rl = {"down": 95}, {"down": 80}
    for change in [
        {"mae_mm": 0.3},
        {"interval_range_s": 0.20},
        {"max_beat_error_s": 0.15},
        {"cuts": 3},
        {"max_error_mm": 0.7},
        {"contact": 0.75},
        {"success": False},
    ]:
        trial = {**ref, "seconds": 39, "mae_mm": 0.2, **change}
        assert summarize(bc, ref, [rl], [trial])["selected"] == bc
    assert summarize(bc, ref, [rl], [{**ref, "seconds": 39, "mae_mm": 0.2}])["selected"] == rl


def test_late_reseat_delays_cut_without_shortening_follow_or_stroke():
    from types import SimpleNamespace

    student = Student.__new__(Student)
    student.policy = {"down": 95, "hold": 10, "up": 75}
    student.period_steps = 375
    student.events = [{"time_s": 14.62}]
    student.d = SimpleNamespace(time=16.73)
    assert student.segment_steps() == (44, 180, 180)
    student.d.time += 0.5
    assert student.segment_steps() == (38, 180, 180)
    assert student.policy == {"down": 95, "hold": 10, "up": 75}
