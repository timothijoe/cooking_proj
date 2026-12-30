"""Offline phase gates plus the optional coupled physics rollout."""

import json
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from cooking.assets import PROJECT
from cooking.real.resources import MODEL, POSE
from cooking.sponge import ASSETS, INTERPRETER
from cooking.sponge.guard import ARCHIVE, geometry
from cooking.sponge.transfer import Alternating, evaluate

LOADED = np.full(3, 0.31)


def start():
    a = Alternating()
    for _ in range(35):
        a.advance(LOADED, a.wrist[1])
    assert a.phase == "press"
    a.advance(LOADED, a.wrist[1])
    assert a.phase == "move"
    return a


def test_group_order_and_wrist_feedback():
    a = start()
    origin = a.points.copy()
    y = a.wrist[1]
    for _ in range(90):
        a.advance(LOADED, y)
    # The wrist target has moved, but the measured wrist has not.
    assert a.wrist[1] < y
    np.testing.assert_allclose(a.points[:, 1], origin[:, 1])
    assert a.points[0, 2] > origin[0, 2]
    np.testing.assert_allclose(a.points[1:], origin[1:])
    for _ in range(90):
        a.advance(LOADED, a.wrist[1])
    assert a.step == 1 and a.phase == "press"
    np.testing.assert_allclose(origin[:, 1] - a.points[:, 1], [0.008, 0, 0])
    for _ in range(36):
        a.advance(LOADED, a.wrist[1])
    for _ in range(90):
        a.advance(LOADED, a.wrist[1])
    assert np.all(a.points[1:, 2] > origin[1:, 2])
    np.testing.assert_allclose(a.points[0], a.anchor[0])


def test_support_faults_stop():
    a = start()
    with pytest.raises(RuntimeError, match="Lost support"):
        a.advance(np.zeros(3), a.wrist[1])
    a = start()
    y = a.wrist[1]
    with pytest.raises(RuntimeError, match="Wrist"):
        for _ in range(180):
            a.advance(LOADED, y)
    a = Alternating()
    with pytest.raises(RuntimeError, match="No support"):
        for _ in range(300):
            a.advance(np.zeros(3), a.wrist[1])


@pytest.mark.skipif(
    not (
        INTERPRETER.exists()
        and ASSETS.is_dir()
        and MODEL.with_name("right_with_mount.urdf").exists()
        and POSE.exists()
    ),
    reason="needs the optional sponge and teleop assets",
)
@pytest.mark.parametrize(
    ("profile", "guard", "posture"),
    [
        ("coupled", False, None),
        ("endpoint", False, None),
        *[
            pytest.param(
                "endpoint",
                True,
                posture,
                marks=pytest.mark.skipif(not ARCHIVE.is_file(), reason="needs archived right guard"),
            )
            for posture in (None, "compact", "upright")
        ],
    ],
)
def test_right_hand_two_rounds(tmp_path, profile, guard, posture):
    out = tmp_path / "sim"
    subprocess.run(
        [
            INTERPRETER,
            "-E",
            "-s",
            "-m",
            "cooking.sponge.transfer",
            out,
            "--profile",
            profile,
            *(["--guard"] if guard else []),
            *([f"--{posture}", "--lift-mm", "6", "6.5", "6"] if posture else []),
        ],
        check=True,
        cwd=PROJECT,
    )
    report = json.loads((out / "report.json").read_text())
    assert report["passed"]
    assert report["wrist_total_mm"] == pytest.approx(16, abs=0.2)
    np.testing.assert_allclose(report["tip_total_mm"], 16, atol=0.5)
    assert report["max_finger_delta_deg"] < 8
    with np.load(out / "trajectory.npz") as archive:
        trace = dict(archive)
    assert trace["qpos"].shape[1] == 27 + 3 * 180
    assert evaluate(trace, profile)["passed"]
    if guard:
        assert report["guard_mass_kg"] == pytest.approx(0.011)
        assert report["guard_finger_contact"] is True
        assert report["guard_geometry"] == "Guard/g72"
        root = ET.parse(out / "model.xml")
        mesh = root.find("asset/mesh[@name='guard']")
        v, faces = geometry()
        np.testing.assert_array_equal(np.fromstring(mesh.get("vertex"), sep=" "), v.ravel())
        np.testing.assert_array_equal(np.fromstring(mesh.get("face"), sep=" ", dtype=int), faces.ravel())
        body = root.find(".//body[@name='r_middle_finger_middle']/body[@name='guard']")
        assert body.attrib == {"name": "guard"}
        if posture == "upright":
            assert report["upright"] and not report["compact"]
            np.testing.assert_allclose(report["initial_target_xy_mm"], [[-16, -2], [4, 13], [29, 9]])
            np.testing.assert_array_equal(report["wrist_rotation_xyz_deg"], [0, 0, 0])
            assert report["palm_tilt_peak_deg"] < 0.01
            assert report["palm_deviation_peak_deg"] < 0.1
            assert report["initial_index_middle_x_mm"] == pytest.approx(20, abs=0.1)
            assert report["index_abduction_abs_peak_deg"] < 2
            assert report["front_reverse_mm"] == 0
            assert report["front_to_A_max_mm"] < 0.5
        elif posture == "compact":
            np.testing.assert_allclose(report["initial_target_xy_mm"], [[-17, 2], [3, 13], [29, 9]])
            assert report["initial_index_middle_x_mm"] == pytest.approx(20, abs=0.1)
            assert report["initial_index_middle_3d_mm"] < 24
            assert report["index_abduction_abs_peak_deg"] < 2
            assert report["front_reverse_mm"] == 0
            assert report["front_to_A_max_mm"] < 0.3
        else:
            np.testing.assert_allclose(report["initial_target_xy_mm"], [[-41, -1], [8, 13], [29, 9]])
        assert report["index_min_gap_mm"] > 2
        assert trace["index_gap"].shape == trace["a_y"].shape
        assert report["index_min_gap_mm"] == pytest.approx(1000 * trace["index_gap"].min())
        lo, hi = (5.6, 6.4) if posture else (8.0, 8.3)
        assert all(lo < lift < hi for step in report["steps"] for lift in step["tip_lift_mm"])
        gaps = trace["index_gap"].copy()
        gaps[150, 3] = -0.00001
        assert not evaluate(dict(trace, index_gap=gaps), profile)["passed"]
        np.testing.assert_allclose(trace["guard_xyz"][:, :, 1], trace["a_y"], rtol=0, atol=1e-10)
        start, finish = [np.flatnonzero((trace["phase"] == "move") & (trace["step"] == k))[0] for k in (0, 2)]
        z = trace["guard_xyz"][start:finish, :, 2]
        assert (z.max() - z[0, 0]) * 1000 == pytest.approx(6.25 if posture else 7.44, abs=0.05)
    if profile == "endpoint":
        endpoint = report["endpoint"]
        assert endpoint["negative_steps"] == 0
        assert endpoint["max_reverse_mm"] == 0
        assert endpoint["retreat_mm"][2] == pytest.approx(8, abs=0.1)
        assert endpoint["retreat_mm"][4] == pytest.approx(16, abs=0.1)
        assert max(step["support_xy_max_mm"] for step in report["steps"]) < 0.3
        # Inject a reversal inside a control frame without altering either endpoint.
        i = np.argmax(trace["phase"] == "move") + 75
        changed = trace["a_y"].copy()
        changed[i, 3] += 0.0001
        assert not evaluate(dict(trace, a_y=changed), profile)["passed"]
    else:
        assert report["endpoint"]["max_reverse_mm"] == pytest.approx(1.56, abs=0.02)
    # A missed contact at just one physics substep must fail the independent audit.
    i = np.argmax(trace["phase"] == "move") + 90
    trace["forces"][i, 4, 1] = 0.0
    assert not evaluate(trace, profile)["passed"]


def test_independent_lift_targets():
    a = Alternating(profile="endpoint", lift_mm=[6, 7, 4])
    for _ in range(36):
        a.advance(LOADED, a.wrist[1])
    for moving, delta in (([0], [0.006]), ([1, 2], [0.007, 0.004])):
        for _ in range(90):
            a.advance(LOADED, a.wrist[1])
        np.testing.assert_allclose(a.points[moving, 2] - a.anchor[moving, 2], delta)
        for _ in range(90 + 36):
            a.advance(LOADED, a.wrist[1])
    for bad in ([5, 6], [0, 5, 5], [5, 6, np.nan]):
        with pytest.raises(ValueError, match="positive fingertip"):
            Alternating(lift_mm=bad)
