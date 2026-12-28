"""Regression for the free lateral slide and the known index interference."""

import json
import subprocess

import numpy as np
import pytest

from cooking.assets import PROJECT
from cooking.cutting.setup750 import KIT
from cooking.real.resources import MODEL, POSE
from cooking.sponge import ASSETS, INTERPRETER


@pytest.mark.skipif(
    not (
        INTERPRETER.exists()
        and ASSETS.is_dir()
        and MODEL.with_name("right_with_mount.urdf").exists()
        and POSE.exists()
        and (KIT / "cleaver/cleaver_mm.stl").exists()
        and (KIT / "cleaver/cleaver.glb").exists()
    ),
    reason="needs sponge, Wuji 2, and V1 cleaver assets",
)
@pytest.mark.parametrize("case", ["oblique39", "vertical53", "release39"])
def test_knife_follow(tmp_path, case):
    out = tmp_path / case
    subprocess.run(
        [INTERPRETER, "-E", "-s", "-m", "cooking.sponge.knife_follow", out, "--case", case],
        check=True,
        cwd=PROJECT,
    )
    report = json.loads((out / "report.json").read_text())
    with np.load(out / "trajectory.npz") as a:
        assert a["ctrl"].shape[1] == 27
        assert a["qpos"].shape[1] == 28 + 3 * 180
        assert a["step"].max() == 1
        assert a["qpos"][:, 27].max() < 0.020
        assert a["qpos"][:, 27].min() > -0.004
        assert a["lip_gap"].shape == (len(a["qpos"]) - report["start_sample"] + 1, 3)
    assert report["initial_middle_gap_mm"] > 0
    assert report["support_min_N"] > 0.1
    assert report["tip_net_mm"][0] == pytest.approx(8, abs=0.2)
    assert max(abs(v) for v in report["tip_net_mm"][1:]) < 0.1
    assert min(report["other_min_gap_mm"].values()) > 0
    if case == "oblique39":
        assert report["face_only_follow"]
        assert report["middle_face_steps"] == report["physics_steps"]
        assert report["middle_min_above_edge_mm"] > 15
        assert report["index_contact_steps"] == 0
        assert report["index_min_gap_mm"] == pytest.approx(1.61, abs=0.1)
        assert report["knife_net_mm"] == pytest.approx(3.28, abs=0.1)
        assert report["min_lip_gap_mm_5ms"]["middle_finger"] > 3
    elif case == "release39":
        assert report["preload_N"] == 0
        assert report["middle_contact_fraction"] < 0.1
        assert report["middle_max_open_mm"] > 3.8
        assert report["knife_net_mm"] <= 0
    else:
        assert not report["face_only_follow"]
        assert report["middle_face_steps"] == 0
        assert report["middle_max_open_mm"] > 1
        assert report["index_peak_N"] > 0.4
        assert report["index_loaded_ms"] > 100
        assert report["min_lip_gap_mm_5ms"]["index_finger"] > 2
