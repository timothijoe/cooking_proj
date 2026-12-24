"""Exercise the per-cut scheduler without requiring local model files."""

from types import SimpleNamespace

import numpy as np
import pytest

from cooking.coordination import ACTIONS, INPUTS, Adaptive, slice_score
from cooking.learning import stats
from cooking.regrasp import FingerTransfer


def test_scheduling_preserves_anchor_and_updates_only_future_feed():
    r = Adaptive.__new__(Adaptive)
    r.profile = FingerTransfer(14, 29.5, 94.5, 11, 1.5)
    r.task = SimpleNamespace(loads=np.full(3, 0.55))
    r.policy = {"hold": 5, "window": 18}
    r.overlap, r.window_step = 1, 4
    r.peak_drift = r.error = 0.0
    r.interval = r.sampler = None
    r.events, r.plan = [], []
    r.d = SimpleNamespace(time=1.0)
    # Force the first action to choose a different hand profile.
    bias = np.zeros(len(ACTIONS))
    bias[3] = 1.0
    r.scheduler = [(np.zeros((len(ACTIONS), INPUTS)), bias)]
    lengths = r.segment_steps()
    assert lengths == [80, 90, 90]
    assert r.task.transfer_profile.steps == 13 and r.loaded_retreat_steps == 35
    assert r.stroke_high == pytest.approx(0.2875)
    bias[0] = 2.0
    for expected in ([80, 93, 90], [80, 93, 93]):
        r.events.append({"contact_fraction": 0.8, "time_s": 1.0})
        r.next_cut()
        assert lengths == expected
        assert r.task.transfer_profile.steps == 13 and r.loaded_retreat_steps == 35
    r.events.append({"contact_fraction": 0.9, "time_s": 1.0})
    r.next_cut()
    assert r.task.transfer_profile == r.profile and r.loaded_retreat_steps == 36
    r.d.time = 1.80
    assert r.segment_steps()[0] == 38


def test_scoring_penalizes_irregularity_contact_and_pitch_errors():
    event = {"contact_fraction": 0.97, "peak_descent_force_n": 2.0}
    score = slice_score(event, 0, 1.8, 1.8)
    assert score > slice_score(event, 0, 1.86, 1.86)
    assert score > slice_score(event, 0, 1.8, 1.86)
    assert score > slice_score(event, 0.2, 1.8, 1.8)
    assert score > slice_score({**event, "contact_fraction": 0.85}, 0, 1.8, 1.8)


def test_varying_targets_do_not_hide_jitter():
    report = {
        "guide": {
            "pitch_mm": 4.25,
            "material_steps_mm": [4.25, 4.25],
            "contact_fraction": 1.0,
            "peak_tip_drift_mm": 0.3,
            "feed_moves": [{"reverse_mm": 0.0}],
        },
        "events": [{"time_s": t} for t in [1.0, 2.8, 4.66]],
        "coordination": [{"target_s": t} for t in [1.86, 1.8, 1.86]],
        "duration_s": 5.0,
    }
    metrics = stats(report)
    assert metrics["max_beat_error_s"] == 0.0
    assert metrics["interval_range_s"] == 0.06
    report["coordination"].pop()
    with pytest.raises(ValueError, match="one scheduling"):
        stats(report)


def test_ppo_learns_a_nonuniform_timing_policy():
    pytest.importorskip("torch")
    from cooking.neural import PPO, export

    learner = PPO(35, inputs=INPUTS, actions=len(ACTIONS))
    before = export(learner.actor)
    steps = [
        {"obs": [0.0] * INPUTS, "action": i, "logp": -np.log(len(ACTIONS)), "reward": float(i)}
        for i in range(len(ACTIONS))
    ]
    update = learner.update([{"steps": steps}])
    assert update["samples"] == len(ACTIONS)
    assert export(learner.actor) != before
