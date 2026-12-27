"""Causality and error/latency accounting for the passive contact benchmark."""

import numpy as np

from cooking.contact_probe import causal_features, confusion, counts_report, decisions, event_metrics


def test_future_measurements_cannot_change_past_features_or_decisions():
    rng = np.random.default_rng(36)
    q, v, tau = rng.normal(size=(3, 80, 3, 4))
    before = causal_features(q, v, tau)
    q[41:] += 100
    v[41:] *= -20
    tau[41:] -= 50
    after = causal_features(q, v, tau)
    np.testing.assert_array_equal(before[:41], after[:41])
    score = rng.random(80)
    predicted = decisions(score, .6, 3)
    score[41:] = 100
    np.testing.assert_array_equal(predicted[:41], decisions(score, .6, 3)[:41])


def test_hysteresis_requires_consecutive_samples_and_does_not_backdate():
    score = np.array([0, .7, .7, .5, .7, .7, .7, .55, .4, .4, .4])
    result = decisions(score, .6, 3)
    assert result.tolist() == [False] * 6 + [True] * 4 + [False]


def test_frame_error_denominators_are_reference_classes():
    y = np.array([1, 1, 1, 0, 0], bool)
    p = np.array([1, 0, 0, 1, 0], bool)
    report = counts_report(confusion(y, p))
    assert report["false_positive_rate"] == .5
    assert report["false_negative_rate"] == 2 / 3
    assert report["precision"] == .5


def test_events_keep_misses_and_preexisting_predictions_out_of_delay_average():
    y = np.zeros(100, bool)
    y[10:30] = y[40:60] = y[70:90] = True
    p = np.zeros(100, bool)
    p[13:35] = p[65:92] = True
    result = event_metrics(y, p)
    assert result["onset"] == {
        "events": 3, "missed": 1, "preexisting_prediction": 1, "delays_ms": [6.0]
    }
    assert result["release"]["delays_ms"] == [10.0, 4.0]
    assert result["release"]["preexisting_prediction"] == 1
    assert result["max_false_positive_bout_ms"] == 10


def test_initial_state_and_short_reference_bouts_are_not_latency_events():
    y = np.zeros(50, bool)
    y[:15] = y[20:24] = True
    result = event_metrics(y, y)
    assert result["onset"]["events"] == 0
    assert result["release"]["events"] == 1
