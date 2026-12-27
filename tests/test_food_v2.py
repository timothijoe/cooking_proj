"""Regression checks for the optional V2 geometry and FEM dependencies."""

import json
from dataclasses import replace

import numpy as np
import pytest

from cooking.assets import PROJECT
from cooking.cutting.geometry import Mesh, closed, mass_properties
from cooking.food.bench import stroke
from cooking.food.catalog import MESH_ROOT, load_catalog, load_mesh

pytest.importorskip("scipy")
pytest.importorskip("shapely", minversion="2.1")
from cooking.food_v2.pepper import ShellCutter, hollow
from cooking.food_v2.tofu import Tofu, hex_stiffness

CONFIG = json.loads((PROJECT / "manifests/food_physics_v2.json").read_text())


def test_hex_rigid_motion_and_modulus():
    step = np.array([0.002, 0.003, 0.004])
    ke = hex_stiffness(step, 18000, 0.44)
    np.testing.assert_allclose(ke, ke.T, atol=1e-11)
    np.testing.assert_allclose(hex_stiffness(step, 36000, 0.44), 2 * ke)
    eigen = np.linalg.eigvalsh(ke)
    assert abs(eigen[:6]).max() < 1e-10 and eigen[6] > 0


@pytest.mark.skipif(not MESH_ROOT.exists(), reason="V5 meshes required")
@pytest.mark.parametrize("name", CONFIG["pepper_wall_mm"])
def test_pepper_cap_matches_hollow_material(name):
    stock = load_mesh(name)
    mat = load_catalog()[name]
    shell = hollow(stock, CONFIG["pepper_wall_mm"][name], CONFIG["rib_depth_mm"])
    assert closed(shell)
    assert 0 < mass_properties(shell)["volume"] < mass_properties(stock)["volume"]
    cutter = ShellCutter()
    full = stroke(stock, mat, 1, 0.5, 0.05, 30, cutter)
    cut = stroke(shell, mat, 1, 0.5, 0.05, 30, cutter)
    assert cut["two_parts"] and cut["volume_error"] < 1e-6
    assert cut["area_mm2"] < full["area_mm2"] and cut["work_mj"] < full["work_mj"]
    assert sum(cut["masses_kg"]) == pytest.approx(mat.mass_kg)
    for part in cutter.parts:
        assert set(part.materials) == {0, 1, 2}
        tri = part.vertices[part.triangles[part.materials == 1]]
        areas = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
        assert areas.sum() == pytest.approx(cut["area_mm2"], rel=0.005)
        f = part.triangles
        edges = np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
        assert len(np.unique(edges, axis=0)) == len(edges)


def test_pressure_unloading_and_recovery():
    mat = load_catalog()["tofu_block"]
    stock = Mesh(np.array([[0.0, 0, 0], [0.028, 0.038, 0.0256]]), None, None)
    cfg = {**CONFIG["tofu"], "grid": [8, 10, 6]}
    body = Tofu(stock, mat, **cfg)
    stiff = Tofu(stock, replace(mat, young_pa=2 * mat.young_pa), **cfg)
    u0, force = body.advance(-0.0002, 0.04)
    assert force == 0 and not u0.any()
    u, force = body.advance(0.0015, 0.04)
    assert force > 0
    assert stiff.advance(0.0015, 0.04)[1] == pytest.approx(2 * force)
    tip = body.contacts[body.tip]
    assert u[tip, 2] == pytest.approx(-0.0015)
    assert np.ptp(u[:, 0]) > 0 and not u[body.points[:, 2] == 0].any()
    u1, force = body.advance(-0.004, 0.04)
    assert force == 0 and u[tip, 2] < u1[tip, 2] < 0
    for _ in range(60):
        u2, f = body.advance(-0.004, 0.04)
    assert f == 0 and np.abs(u2).max() < 1e-7
    with pytest.raises(ValueError):
        body.advance(0.01, 0.04)
