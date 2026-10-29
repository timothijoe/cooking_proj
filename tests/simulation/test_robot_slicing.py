"""Mechanical interface and partial-cut regressions for the coupled slicer."""
import numpy as np
import pytest

from twin_sim.cutting.core import CutConfig, CuttingSimulation
from twin_sim.cutting.robot import (RobotSlicer, contact_kernel,
                                    cut_history, hull_query, knife_path)
from twin_sim.cutting.score import components


def test_convex_contact_matches_cube_face_edge_and_inside():
    from scipy.spatial import ConvexHull
    from itertools import product
    vertices = np.array(list(product((-1., 1.), repeat=3)))
    hull = ConvexHull(vertices)
    triangles = vertices[hull.simplices]
    for p, expected in [([0., 0., 0.], -1.), ([2., 0., 0.], 1.),
                        ([2., 2., 0.], np.sqrt(2.))]:
        normal, distance = hull_query(np.array(p), triangles, hull.equations)
        assert distance == pytest.approx(expected)
        assert np.linalg.norm(normal) == pytest.approx(1.)


def test_partial_edge_keeps_bridge_full_edge_disconnects_and_withdraw_does_not_heal():
    s = CuttingSimulation(CutConfig())
    velocity = np.zeros_like(s.x)
    for edge in np.linspace(.04, .017, 30):
        cut_history(s.x, velocity, s.sides, np.array([0., 0., edge+.02]), np.eye(3),
                    np.array([0., 0., -.03, 0., 0., 0.]), s.half_size, .0075, .0005, 0)
    assert np.any(s.sides != 0)
    assert len(components(s.nodes, s.weights, s.sides)[1]) == 1
    for edge in np.linspace(.017, -.004, 30):
        cut_history(s.x, velocity, s.sides, np.array([0., 0., edge+.02]), np.eye(3),
                    np.array([0., 0., -.03, 0., 0., 0.]), s.half_size, .0075, .0005, 0)
    assert len(components(s.nodes, s.weights, s.sides)[1]) == 2
    codes = s.sides.copy()
    cut_history(s.x, velocity, s.sides, np.array([0., 0., .10]), np.eye(3),
                np.array([0., 0., .03, 0., 0., 0.]), s.half_size, .0075, .0005, 0)
    np.testing.assert_array_equal(s.sides, codes)


def test_contact_impulse_balances_linear_and_angular_momentum_at_common_point():
    x = np.array([[.006, 0., .02]])
    v = np.array([[-.1, .2, -.3]])
    origins = np.array([[0., 0., -.1], [0., 0., .02]])
    rotations = np.tile(np.eye(3), (2, 1, 1))
    body_origins = np.array([[0., 0., 0.], [-.1, .2, .15]])
    half = np.array([.006, .1, .05])
    bounds = np.array([np.zeros((2, 3)), [-half, half]])
    world = bounds+origins[:, None, :]
    impulse, wrench, loads, _, _ = contact_kernel(x, v, origins, rotations, body_origins,
        np.zeros((2, 6)), np.tile(np.eye(6), (2, 1, 1)), np.zeros((0, 3, 3)),
        np.zeros((0, 4)), np.array([0, 0, 0]), bounds, world, np.array([0, 1]),
        np.zeros((2, 1, 3)), np.zeros(1), .003, .001, .00025, .1,
        half, .015, False, .001, .65, .5)
    assert loads[1] > 0
    np.testing.assert_allclose(impulse.sum(axis=0)+wrench[:, :3].sum(axis=0), 0., atol=1e-14)
    angular = np.cross(x, impulse).sum(axis=0)+(wrench[:, 3:]+
        np.cross(body_origins, wrench[:, :3])).sum(axis=0)
    np.testing.assert_allclose(angular, 0., atol=1e-14)


def test_robot_has_no_rigid_food_and_command_moves_real_right_actuators():
    robot = RobotSlicer()
    assert robot.model.nq == 34
    assert robot.model.nbody == 46
    assert all('potato' not in robot.model.body(i).name for i in range(robot.model.nbody))
    before = robot.data.ctrl[robot.right.actuator_ids].copy()
    center = robot.initial_center.copy(); center[2] -= .003
    robot.command(center, loads=np.full(3, .65))
    assert np.linalg.norm(robot.data.ctrl[robot.right.actuator_ids]-before) > .001
    assert robot.hand_qids.size == 20
    assert not set(robot.hand_act) & set(robot.right.actuator_ids)
    assert all(robot.model.actuator_forcelimited)
    initial = robot.data.qpos.copy()
    robot.step()
    assert np.linalg.norm(robot.data.qfrc_applied) > .01
    assert np.linalg.norm(robot.data.qpos-initial) > 1e-8
    assert robot.max_interface_error < 1e-12


def test_negative_control_does_not_enable_fracture():
    for t in np.linspace(0., 6., 100):
        for mode in ('hover', 'no-fracture'):
            _, _, cutting, _ = knife_path(t, 2, mode)
            assert not cutting


def test_timeout_preserves_serializable_evidence_and_scores_as_failure(tmp_path):
    import json
    from twin_sim.cutting.robot import run_robot_slicing
    from twin_sim.cutting.robot_score import score_robot_slicing
    result = run_robot_slicing(tmp_path/'timeout', cuts=1, max_wall_s=1e-9)
    assert not result['success']
    report = json.loads((tmp_path/'timeout'/'report.json').read_text())
    assert 'TimeoutError' in report['error']
    assert not score_robot_slicing(tmp_path/'timeout')['success']
    with pytest.raises(FileExistsError):
        run_robot_slicing(tmp_path/'timeout')
