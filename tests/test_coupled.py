"""Coupled motion, the optional trainer and checkpoint screening."""

from types import SimpleNamespace

import numpy as np
import pytest

from cooking.coupled import Coupled, layers, predict
from cooking.cutting.guided import HOVER
from cooking.learning import write_json
from cooking.ppo import select_episode


def test_overlap_is_only_for_intra_group_feeds():
    arm = Coupled.__new__(Coupled)
    arm.policy = {"up": 40, "down": 68, "hold": 10}
    arm.events = [{}]
    arm.overlap = 4
    arm.window = 86
    arm.actor = None
    arm.progress = lambda u: u * u * (3 - 2 * u)
    arm.world = lambda: SimpleNamespace(vertices=np.array([[0.4, 0, 0.282]]))
    raised = list(arm.heights(False))
    assert len(raised) == 36
    assert raised[-1] > arm.feed_floor
    feed = np.array([arm.feed_height() for _ in range(86)])
    assert np.all(np.diff(feed) > 0) and feed[0] > raised[-1]
    assert feed[-1] == HOVER
    arm.events = [{}, {}, {}]
    full = list(arm.heights(False))
    assert len(full) == 40 and full[-1] == HOVER
    assert not arm.tail


def test_feed_stops_below_current_stock_clearance():
    arm = Coupled.__new__(Coupled)
    arm.tail = 0.1
    arm.feed_floor = 0.283
    arm.world = lambda: SimpleNamespace(vertices=np.array([[0, 0, 0.285]]))
    arm.d = SimpleNamespace(site=lambda _: SimpleNamespace(xpos=np.array([0, 0, 0.2855])))
    arm.guide_y = arm.blade_y = lambda: 0
    with pytest.raises(RuntimeError, match="feed path"):
        arm.sample_feed()


def test_sample_needs_updated_actor_and_stable_cadence(tmp_path):
    metrics = {
        "success": True,
        "cuts": 9,
        "contact": 0.95,
        "max_reverse_mm": 0.08,
        "seconds": 33,
        "mae_mm": 0.2,
        "max_error_mm": 0.5,
        "transfer_mae_mm": 0.3,
        "max_beat_error_s": 0.0,
        "interval_range_s": 0.0,
    }
    for epoch in range(3):
        folder = tmp_path / f"round{epoch}"
        folder.mkdir()
        write_json(
            folder / "0.result.json",
            {"metrics": dict(metrics, interval_range_s=0.12 if epoch == 1 else 0.0)},
        )
        write_json(folder / "0.json", {"seed": epoch})
        if epoch < 2:
            assert select_episode(tmp_path) is None
    assert select_episode(tmp_path) == "round2/0.json"


def test_export_and_ppo_update():
    torch = pytest.importorskip("torch")
    from cooking.neural import PPO, export

    model = PPO(28)
    obs = [[float(i == j) for i in range(8)] for j in range(5)]
    episodes = [
        {"steps": [{"obs": x, "action": i, "logp": -np.log(5.0), "reward": float(i)}]}
        for i, x in enumerate(obs)
    ]
    before = export(model.actor)
    info = model.update(episodes)
    after = export(model.actor)
    assert before != after
    assert info["samples"] == 5 and np.isfinite(info["value_loss"])
    got = predict(layers(after), np.asarray(obs[1]))
    target = model.actor(torch.tensor(obs[1], dtype=torch.float64)).detach().numpy()
    np.testing.assert_allclose(got, target, atol=1e-12)
