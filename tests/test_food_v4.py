"""Regression tests for the optional V4 mechanics and the contact audit."""

import json

import numpy as np
import pytest

from cooking.assets import OUTPUTS
from cooking.cutting.geometry import MCut, cutter_quad, mass_properties
from cooking.cutting.stock import split
from cooking.food.catalog import MESH_ROOT, load_catalog

pytest.importorskip("scipy")
from cooking.food_v4.stock import Stock
from cooking.food_v4.trial import CONFIG, tofu


def test_normal_force_resists_lateral_motion():
    cfg = json.loads(CONFIG.read_text())
    cfg["grid"] = [6, 8, 4]
    mat = load_catalog()["tofu_block"]
    b = Stock([0.038, 0.047, 0.026], mat, cfg)
    no_fingers = (np.zeros(3), np.zeros((3, 2)), np.zeros((3, 2)))
    b.normal = 0.03
    b.planar(*no_fingers, 0.002, 0.085)
    assert b.q[1] == 0
    b.normal = 0.0
    b.planar(*no_fingers, 0.002, 0.085)
    assert b.q[1] > 0


@pytest.mark.skipif(not MESH_ROOT.exists(), reason="V5 mesh required")
def test_stock_separation_and_remesh():
    cfg = json.loads(CONFIG.read_text())
    mesh, food = tofu(cfg)
    size = np.ptp(mesh.vertices, axis=0)
    assert size[1] == pytest.approx(0.04725)
    assert size[2] == pytest.approx(0.0256, abs=1e-6)
    cfg["grid"] = [6, 14, 4]
    b = Stock(size, food, cfg)
    b.prev[len(b.prev) // 2] = 0.015
    center = b.xy.T @ b.prev
    (stock, slice_), error = split(MCut(), mesh, cutter_quad([0, 1, 0], -0.0204), 1)
    block, shift = b.remesh(mesh, stock)
    assert block.grid[1] == 13
    assert block.prev.sum() == pytest.approx(b.prev.sum())
    np.testing.assert_allclose((block.xy + shift).T @ block.prev, center, atol=1e-10)
    assert block.mat.mass_kg == pytest.approx(
        food.mass_kg * (1 - mass_properties(slice_)["volume"] / mass_properties(mesh)["volume"])
    )
    assert error < 1e-6
    b.prev[0] = 0.001
    with pytest.raises(RuntimeError, match="loaded finger"):
        b.remesh(mesh, stock)


@pytest.mark.parametrize("case", ["nominal", "fine"])
def test_recorded_alternating_strokes(case):
    folder = OUTPUTS / "food_physics_v4" / "tapered" / case
    if not (folder / "report.json").is_file():
        pytest.skip("Local V4 result required")
    report = json.loads((folder / "report.json").read_text())
    with np.load(folder / "trial.npz") as a:
        t = a["tool"]
        x = a["records"]
        p = np.repeat(a["phase"], 5)
        touch = np.flatnonzero(t[:, 0] > 0)[0]
        assert np.all(t[touch:, 0] > 0)
        assert np.all(x[touch:, 2] >= 0.01)
        assert np.all(x[p == "down", 1:4] >= 0.01)
        assert np.all(t[touch:, 5] > 0.008)
        assert np.all(t[:, 9] > 0.002)
        for stage, moving in [("index", 0), ("ring", 2)]:
            f = x[p == stage, 1:4]
            assert f[:, moving].min() == 0 and np.min(np.delete(f, moving, axis=1)) >= 0.01
        assert np.count_nonzero((p[1:] == "down") & (p[:-1] != "down")) == 3
        assert np.max(a["strain"]) == pytest.approx(report["peak_compression"])
        assert report["passed"] and report["continuous"]["samples"] == len(t) - touch
        assert all(3.1 < e["thickness_mm"] < 3.3 for e in report["events"])
