import json

import numpy as np
import pytest

from cooking.metrics import record
from cooking.regrasp import Regrasp
from cooking.robot import Robot
from cooking.scene import FINGERS, HOME, Models


def test_dual_arm_and_hand():
    robot = Robot(dual=True)
    assert robot.m.nu == 34
    initial = robot.d.qpos.copy()
    for side in ("left", "right"):
        target = HOME + 0.025
        p, rot = robot.fk(target, side)
        q = robot.ik(p, rot, HOME, side)
        got, r = robot.fk(q, side)
        np.testing.assert_allclose(got, p, atol=1e-6)
        np.testing.assert_allclose(r, rot, atol=1e-6)
    np.testing.assert_array_equal(robot.d.qpos, initial)
    hand = initial[robot.hand.q]
    hand[0] += 0.05
    robot.command(right=np.full(7, 0.01), hand=hand)
    robot.step(200)
    assert robot.d.qpos[robot.hand.q[0]] > 0.04
    assert robot.d.qpos[robot.arms["right"].q[0]] > 0.005
    assert robot.m.actuator_forcelimited.all()
    assert robot.d.time == pytest.approx(0.4)
    old = robot.targets.copy()
    for bad in (np.zeros(19), np.full(20, np.nan), np.full(20, 5)):
        with pytest.raises(ValueError):
            robot.command(left=HOME + 0.01, hand=bad)
        np.testing.assert_array_equal(robot.targets, old)
    with pytest.raises(ValueError):
        robot.ik([0, 0, 10], np.eye(3), HOME)


def test_model_override(tmp_path):
    with pytest.raises(FileNotFoundError, match="ROBOTIC_UTILS"):
        Robot(models=Models(hand=tmp_path / "missing.xml"))


@pytest.mark.parametrize("height,segments", [(0.04, 3), (0.052, 1), (0.066, 1)])
def test_regrasp(tmp_path, height, segments):
    robot = Robot(height=height)
    task = Regrasp(robot, segments=segments)
    assert robot.m.nu == 27
    assert robot.m.nv == 27 + 6
    assert "potato_height_m" not in task.observe()
    assert robot.d.ncon == 0
    for finger in FINGERS:
        for joint, bone in (("pip", "middle"), ("dip", "distal")):
            body = robot.m.body(f"l_{finger}_{bone}").id
            g = np.flatnonzero(robot.m.geom_bodyid == body)[0]
            lead = robot.d.geom_xpos[g, 1] - robot.d.joint(f"l_{finger}_{joint}").xanchor[1]
            assert lead > 0.001, (finger, joint, lead)
    trace, report = record(task, tmp_path / "run")
    assert report["success"], report
    assert report["phases"] == [
        "READY",
        "APPROACH",
        "ESTABLISH_SUPPORT",
        "SUPPORT_RETREAT",
        "RELEASE_MOVE",
        "RESEAT",
        "SETTLE",
        "HOLD",
    ]
    assert json.loads((tmp_path / "run/report.json").read_text())["success"]
    with np.load(tmp_path / "run/rollout.npz") as saved:
        np.testing.assert_equal(saved["qpos"][-1], robot.d.qpos)
    assert report["peak_tip_drift_mm"] < 1
    assert report["peak_food_drift_mm"] < 5
    assert report["landing_xy_error_mm"] < 3
    assert abs(report["wrist_retreat_mm"] - 14) < 1
    loads = trace["fingertip_tactile_n"]
    assert (loads[trace["phase"] == "HOLD"] > 0.1).all()
    assert (loads[trace["phase"] == "RELEASE_MOVE"].max(axis=1) < 0.01).sum() > 20
    if height == 0.052:
        _, second = record(task, tmp_path / "again")
        assert second["success"], second


def test_fault_on_missing_contact(monkeypatch):
    task = Regrasp(Robot())
    monkeypatch.setattr(task.r, "step", lambda: np.zeros(3))
    with pytest.raises(RuntimeError, match="No food"):
        list(task.run())
    assert task.phase == "FAULT"
