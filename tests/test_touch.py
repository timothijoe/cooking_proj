"""Left-hand force policy, prospective readiness labels and independent verification."""

from types import SimpleNamespace

import numpy as np
import pytest

from cooking.touch import Touch, examples, infer


def controller(logit=8.0):
    w = np.zeros((2, 5))
    w[0, 0] = 10
    model = Touch({"weights": [(w, [0, logit])], "threshold": 0.98})
    for _ in range(5):
        model.observe(np.array([1.2, 0.55, 0.2]))
    return model


def hand(model, measurements, cut=3):
    task = SimpleNamespace(
        r=SimpleNamespace(d=SimpleNamespace(time=0.0), events=[None] * cut),
        loads=model.history[-1],
        tips=np.zeros((3, 3)),
    )
    rows = iter(measurements)

    def tick():
        task.loads = np.array(next(rows))
        task.r.d.time += 0.01
        model.observe(task.loads)

    task.tick = tick
    return task


def test_future_for_labels_only(tmp_path):
    path = tmp_path / "example.npz"
    phase = np.array(["RELEASE_MOVE"] * 5 + ["RESEAT"] * 10 + ["SETTLE"] * 20 + ["HOLD"] * 20)
    loads = np.full((len(phase), 3), 0.55)
    np.savez(path, phase=phase, loads_n=loads)
    x, y, label = next(examples(path, 3))
    assert label.all()
    loads[24, 2] = 0.9
    np.savez(path, phase=phase, loads_n=loads)
    x2, y2, label2 = next(examples(path, 3))
    assert np.array_equal(x, x2) and np.array_equal(y, y2)
    assert label2.tolist() == [True, True, False]


def test_each_finger_bounded_and_confirmation_overlaps_preparation():
    policy = controller()
    dz, ready = infer(policy.model, policy.history)
    assert 0 < dz[0] <= 0.00012 and dz[1] == 0 and -0.00012 <= dz[2] < 0
    assert ready.min() > 0.98
    task = hand(policy, [[0.55, 0.9, 0.55]] + [[0.55] * 3] * 6)
    phases = list(policy.reseat(task, 5))
    assert phases == ["RESEAT"] * 2 + ["HOLD"] * 5
    assert policy.pending == 15
    for _ in range(15):
        policy.observe(np.full(3, 0.55))
    assert policy.pending == 0 and not policy.events[-1]["miss"]


def test_prediction_does_not_override_bad_feedback():
    policy = controller()
    task = hand(policy, [[0.55] * 3] * 6)
    list(policy.reseat(task, 5))
    with pytest.raises(RuntimeError, match="load band"):
        policy.observe(np.array([0.55, 0.75, 0.55]))
    assert policy.events[-1]["miss"]


def test_low_score_cannot_pass_with_in_band_forces():
    policy = controller(logit=0)
    task = hand(policy, [[0.55] * 3] * 240)
    with pytest.raises(RuntimeError, match="did not confirm"):
        list(policy.reseat(task, 5))


def test_final_hold_finishes_entire_audit():
    policy = controller()
    task = hand(policy, [[0.55] * 3] * 21, 9)
    assert list(policy.reseat(task, 5)).count("HOLD") == 20
    assert len(policy.events[-1]["future"]) == 20 and not policy.pending
