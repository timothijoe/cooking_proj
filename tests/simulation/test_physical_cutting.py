"""Cut topology, tool/material coupling and saved-state acceptance."""
import json

import numpy as np
import pytest

pytest.importorskip('numba', reason='Use .venv-cutting for optional cutting physics')
pytest.importorskip('scipy')

from twin_sim.cutting.core import (CutConfig, CuttingSimulation, assign_cut_sides,
                                  couple_grids, rigid_contacts)
from twin_sim.cutting.score import components, score_directory
from twin_sim.cutting.task import knife_target, make_material


def test_partial_cut_keeps_an_uncut_mechanical_bridge_and_history():
    sim = CuttingSimulation(CutConfig(size=(.015, .015, .015)))
    assert len(components(sim.nodes, sim.weights, sim.sides)[1]) == 1
    half = np.array([.0005, .02, .02])
    assign_cut_sides(sim.x, sim.velocity, sim.sides, np.array([0., 0., .03]),
                     np.array([0., 0., -.03]), half, .0075, .00025)
    assert np.count_nonzero(sim.sides) > 0
    assert np.count_nonzero(sim.sides == 0) > 0
    assert len(components(sim.nodes, sim.weights, sim.sides)[1]) == 1
    assign_cut_sides(sim.x, sim.velocity, sim.sides, np.array([0., 0., .02]),
                     np.array([0., 0., -.03]), half, .0075, .00025)
    assert len(components(sim.nodes, sim.weights, sim.sides)[1]) == 2
    before = sim.sides.copy()
    # Withdrawal and another cut cannot reconnect the first two sides.
    assign_cut_sides(sim.x, sim.velocity, sim.sides, np.array([.1, 0., .1]),
                     np.array([0., 0., .03]), half, .0075, .00025, cut_index=1)
    np.testing.assert_array_equal(sim.sides, before)


def test_disconnected_grid_transfer_cannot_weld_separate_pieces():
    mass = np.array([[0.], [1.], [1.]])
    momentum = np.array([[[0., 0., 0.]], [[1., 0., 0.]], [[-1., 0., 0.]]])
    result = couple_grids(mass, momentum)
    np.testing.assert_array_equal(result, momentum)
    np.testing.assert_allclose(result.sum(axis=0), momentum.sum(axis=0), atol=1e-14)


def test_material_contact_has_equal_and_opposite_blade_impulse():
    x = np.array([[.0006, 0., .025]])
    velocity = np.zeros_like(x)
    impulse, reaction, torque, board, overlap, work = rigid_contacts(
        x, velocity, np.array([0., 0., .04]), np.array([.02, 0., -.04]),
        np.array([.0005, .02, .02]), .001, .0001, .2, .00025,
        .1, .3, .2, .05, .1, np.zeros((2, 1, 3)), np.zeros(1), 1e-5, True)
    assert np.linalg.norm(reaction) > 0
    np.testing.assert_allclose(impulse.sum(axis=0)+reaction, 0., atol=1e-14)
    np.testing.assert_array_equal(board, np.zeros(3))


def test_dynamic_blade_responds_to_drive_limit_without_state_injection():
    strong = CuttingSimulation(CutConfig(size=(.015, .015, .015), drive_force_limit=10.))
    weak = CuttingSimulation(CutConfig(size=(.015, .015, .015), drive_force_limit=.001))
    initial = strong.blade_x.copy()
    target = np.array([0., 0., -.004])
    for _ in range(20):
        a, b = strong.step(target, cutting=False), weak.step(target, cutting=False)
        assert np.linalg.norm(a['momentum_residual_ns']) < 1e-10
        assert np.linalg.norm(b['momentum_residual_ns']) < 1e-10
    assert initial[2]-strong.blade_x[2] > 100*(initial[2]-weak.blade_x[2])
    assert not strong.sides.any() and not weak.sides.any()


def test_sampling_and_commands_are_bounded_and_never_supply_a_material_probe():
    for food in ('potato', 'banana'):
        sim = make_material(food)
        assert 100 < len(sim.x) < 4000
        assert len(components(sim.nodes, sim.weights, sim.sides)[1]) == 1
    with pytest.raises(ValueError):
        make_material('apple')
    target, cut, active, phase = knife_target(2.7, [-.02, .02], .042, 'uncut')
    assert target[2] == .042 and not active
    target, cut, active, phase = knife_target(4., [-.02, .02], .042, 'full')
    assert phase == 'PUSH' and not active


def test_rescoring_rejects_modified_physical_artifacts(tmp_path):
    (tmp_path/'states.npz').write_bytes(b'changed')
    (tmp_path/'manifest.json').write_text(json.dumps({'sha256': {'states.npz': 'wrong'}}))
    with pytest.raises(ValueError, match='hash mismatch'):
        score_directory(tmp_path)


def test_smooth_surface_follows_native_translation_without_visual_separation():
    from twin_sim.cutting.surface import LinkedVolumeSurface
    sim = CuttingSimulation(CutConfig(size=(.015, .015, .015)))
    labels, _ = components(sim.nodes, sim.weights, sim.sides)
    surface = LinkedVolumeSurface(sim.reference, (0.,), size=sim.config.size,
                                  shape='potato', grid_spacing=sim.config.grid_spacing)
    original, faces, _, _ = surface.mesh(sim.x, sim.deformation, sim.sides, labels)
    offset = np.array([.01, -.002, .003])
    moved, _, _, _ = surface.mesh(sim.x+offset, sim.deformation, sim.sides, labels)
    assert len(faces) > 0 and np.isfinite(original).all()
    np.testing.assert_allclose(moved-original, np.tile(offset, (len(original), 1)), atol=1e-12)
