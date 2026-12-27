"""Local model invariants and the opt-in integration path."""

import json
from dataclasses import replace

import numpy as np
import pytest

from cooking.cutting.geometry import MCut, Mesh, mass_properties
from cooking.food.__main__ import main, parse
from cooking.food.arm import Potato750
from cooking.food.bench import slide, stroke
from cooking.food.catalog import FOODS, MESH_ROOT, instance, load_catalog, load_mesh
from cooking.food.response import BladeResponse, indentation

FOOD = load_catalog()["potato"]


def box(z):
    v = np.array(
        [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]],
        float,
    )
    v = v * [0.04, 0.05, 0.02] + [0, 0, z]
    f = np.array(
        [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ]
    )
    return Mesh(v, f, np.zeros(len(f), np.int32))


def test_category_sampling():
    profiles = load_catalog()
    assert len(profiles) == 9 and set(profiles) == set(FOODS)
    batch = parse(["--all", "--seed", "42"]).instances
    for name, material, xyz, _ in batch:
        m, scale = instance(name, profiles[name], seed=42)
        assert m == material
        np.testing.assert_array_equal(scale, xyz)
        assert m.mass_kg == pytest.approx(profiles[name].mass_kg * scale.prod())
    assert indentation(replace(FOOD, young_pa=FOOD.young_pa / 2), 0.052)[
        "linear_depth_mm"
    ] == pytest.approx(2 * indentation(FOOD, 0.052)["linear_depth_mm"])


@pytest.mark.parametrize(
    "args",
    [
        ["--set", "board_mu=nan"],
        ["--set", "poisson=.5"],
        ["--set", "young_pa=-1"],
        ["--all", "--compare", "mass_kg=.1"],
        ["--arm", "--seed", "3"],
        ["--scale", "0", "1", "1"],
        ["--fractions", "0"],
        ["--set", "unknown=1"],
        ["--limit-n", "inf"],
    ],
)
def test_invalid_options(args):
    with pytest.raises(SystemExit):
        parse(args)


def test_empty_gap_and_irreversible_fracture():
    lower, upper = box(0), box(0.03)
    two = Mesh(
        np.vstack([lower.vertices, upper.vertices]),
        np.vstack([lower.triangles, upper.triangles + 8]),
        np.r_[lower.materials, upper.materials],
    )
    blade = BladeResponse(FOOD, two, 1, 0.025)
    assert blade.area == pytest.approx(0.04 * 0.04)
    blade.advance(0.025, 0.05)
    assert blade.cut_fraction == pytest.approx(0.5)
    assert blade.advance(0.06, 0) == 0
    assert blade.cut_fraction == pytest.approx(0.5)
    blade.advance(0, 0.05)
    assert blade.cut_fraction == pytest.approx(1)


def test_fracture_work_and_entry_skin():
    material = replace(FOOD, knife_mu=0, damping_ns_m2=0, skin_mm=0)
    blade = BladeResponse(material, box(0), 1, 0.025)
    assert blade.advance(0.0195, 0.05) == pytest.approx(0.04 * FOOD.fracture_j_m2)
    skin = BladeResponse(replace(material, skin_mm=1), box(0), 1, 0.025)
    assert skin.advance(0.0195, 0.05) == pytest.approx(0.04 * FOOD.fracture_j_m2 * FOOD.skin_factor)
    assert 0 < skin.cut_fraction < blade.cut_fraction
    assert skin.advance(0.016, 0.05) == pytest.approx(0.04 * FOOD.fracture_j_m2)
    assert blade.advance(0.01, 0) == pytest.approx(0.04 * FOOD.fracture_j_m2)


def test_limits_prevent_split():
    # Any attempted geometry commit would call None.cut and fail the test.
    force = stroke(box(0), FOOD, 1, 0.5, 0.05, 0.01, None)
    assert force["state"] == "force_limit" and "pieces" not in force
    soft = stroke(box(0), replace(FOOD, young_pa=20000), 1, 0.5, 0.05, 10, None)
    assert soft["state"] == "compression_limit" and "pieces" not in soft


def test_potato_probes_and_export(tmp_path):
    mesh = load_mesh("potato")
    assert np.ptp(mesh.vertices[:, 2]) == pytest.approx(0.052, abs=1e-6)
    assert slide(mesh, FOOD, 0.55)["travel_mm"] < 0.01
    assert slide(mesh, replace(FOOD, board_mu=0.2), 0.55)["travel_mm"] > 1
    out = tmp_path / "probe"
    args = [
        "--fractions",
        ".5",
        "--compare",
        "fracture_j_m2=8",
        "--compare",
        "board_mu=0.2",
        "--output",
        str(out),
    ]
    main(args)
    base, hard, slick = json.loads((out / "report.json").read_text())["results"]
    cut = base["cuts"][0]
    assert cut["two_parts"] and cut["volume_error"] < 1e-6
    assert sum(cut["masses_kg"]) == pytest.approx(FOOD.mass_kg)
    assert hard["cuts"][0]["peak_n"] > cut["peak_n"]
    assert slick["cuts"][0]["trace"] == cut["trace"]
    assert slick["slide"]["travel_mm"] > base["slide"]["travel_mm"]
    assert all((out / f).stat().st_size for f in ("potato_m.ply", "index.html", "summary.csv"))
    with pytest.raises(FileExistsError):
        main(args)


def test_v5_optional():
    if not MESH_ROOT.exists():
        pytest.skip("Optional V5 assets unavailable")
    for name in FOODS[1:]:
        mesh = load_mesh(name)
        assert mass_properties(mesh)["volume"] > 0
    # The 75% section of the fused bunch is sensitive to MCUT coordinate units.
    cut = stroke(mesh, load_catalog()[name], 1, 0.75, 0.05, 30, MCut())
    assert cut["pieces"] > 2 and not cut["two_parts"]
    assert cut["volume_error"] < 1e-6 and cut["perturbation_mm"] <= 0.001


def test_750_model_and_preconditions():
    r = Potato750(replace(FOOD, mass_kg=0.19, board_mu=0.6), 0.01)
    assert r.m.body("potato").mass[0] == pytest.approx(0.19)
    assert r.m.geom("surface").friction[0] == pytest.approx(0.6)
    with pytest.raises(RuntimeError, match="Uncut"):
        r.separate()
    assert not r.events


def test_missing_mesh_is_reported(tmp_path):
    out = tmp_path / "missing"
    with pytest.raises(RuntimeError, match="Probe failed"):
        main(["--food", "cucumber", "--mesh-root", str(tmp_path), "--output", str(out)])
    assert "cucumber_m.ply" in (out / "index.html").read_text()
    row = json.loads((out / "report.json").read_text())["results"][0]
    assert "error" in row and "cuts" not in row


def test_custom_catalog_requires_nine_valid_profiles(tmp_path):
    catalog = tmp_path / "foods.json"
    catalog.write_text("[]")
    with pytest.raises(ValueError):
        load_catalog(catalog)
