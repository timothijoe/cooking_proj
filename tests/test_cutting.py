import numpy as np
import pytest

from cooking.cutting.dual import Slicer
from cooking.cutting.geometry import (
    MCut,
    closed,
    cutter_quad,
    ellipsoid,
    mass_properties,
)
from cooking.cutting.run import batch, load, save
from cooking.cutting.stock import split


def test_split_asset_roots_and_legacy_replay(monkeypatch, tmp_path):
    from cooking import assets

    monkeypatch.setattr(assets, "ROOT", tmp_path / "robots")
    monkeypatch.setattr(assets, "HANDS", tmp_path / "hands")
    legacy = '<mesh file="@ASSETS@/wuji-description/hand.stl"/><mesh file="@ASSETS@/m6lite750/arm.stl"/>'
    xml = assets.resolve_asset_paths(legacy)
    assert f"{tmp_path}/hands/wuji-description/hand.stl" in xml
    assert f"{tmp_path}/robots/m6lite750/arm.stl" in xml
    encoded = assets.encode_asset_paths(xml)
    assert str(tmp_path) not in encoded
    assert assets.resolve_asset_paths(encoded) == xml


def test_mcut_closed_and_missed():
    mesh = ellipsoid(rings=12, segments=16)
    cutter = MCut()
    pieces, error = split(cutter, mesh, cutter_quad([0, 1, 0], 0.003), 1)
    assert error < 1e-6 and all(closed(p) for p in pieces)
    assert all(mass_properties(p)["mass"] > 0 for p in pieces)
    with pytest.raises(RuntimeError, match="two closed"):
        split(cutter, mesh, cutter_quad([0, 1, 0], 0.10), 1)
    with pytest.raises(ValueError):
        cutter.cut(mesh, np.zeros((2, 3)))


def test_slicing_after_full_descent():
    sim = Slicer()
    sim.peak = 0.1
    with pytest.raises(RuntimeError, match="did not cut through"):
        sim.separate()
    assert not sim.slices
    for phase in sim.run(cycles=1):
        if phase == "CUT_DOWN":
            q, v = sim.d.qpos.copy(), sim.d.qvel.copy()
        if phase == "SPLIT":
            np.testing.assert_array_equal(sim.d.qpos[:-7], q)
            np.testing.assert_array_equal(sim.d.qvel[:-6], v)
            np.testing.assert_array_equal(sim.d.qpos[-7:], sim.d.joint("stock").qpos)
            np.testing.assert_array_equal(sim.d.qvel[-6:], sim.d.joint("stock").qvel)
            assert sim.events[-1]["peak_drag_n"] > 0
            assert sim.events[-1]["volume_error"] < 1e-6
    assert len(sim.slices) == 3 and phase == "HOLD"
    assert sum(
        sim.m.body(n).mass[0] for n in ("potato", "slice_1", "slice_2", "slice_3")
    ) == pytest.approx(0.21)
    assert np.linalg.norm(sim.d.joint("slice_1").qpos - sim.d.joint("stock").qpos) > 0.001


@pytest.mark.parametrize("count", [4, 16])
def test_batch_and_replay(tmp_path, count):
    save(tmp_path, *batch(count))
    model, trace = load(tmp_path)
    assert model.nmocap == len(trace["names"])
    visible = (trace["poses"][:, 1:, 2] > -1).sum(axis=1)
    np.testing.assert_array_equal(visible, np.repeat([count, count * 2, count * 3], [180, 400, 320]))
    assert np.isfinite(trace["poses"]).all()
    assert np.ptp(trace["poses"][-1, 1:, 2]) > 0


def test_rebase_skin_assets_via_runs_symlink(tmp_path):
    from cooking.glove_visuals import _scene_for_output

    experiments = tmp_path / "local/research/experiments"
    source = experiments / "original"
    source.mkdir(parents=True)
    runs = tmp_path / "runs"
    runs.symlink_to(experiments, target_is_directory=True)
    output = runs / "trial/skins"
    output.mkdir(parents=True)
    template = source / "template.xml"
    template.write_text('<mujoco><skin file="glove.skn"/></mujoco>')
    skin = _scene_for_output(runs / "original/template.xml", output).find("skin")
    assert (output / skin.get("file")).resolve() == source / "glove.skn"
