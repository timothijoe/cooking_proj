"""Check the five-cut review clock, overlays and orthographic extents."""

import csv
import json

import numpy as np
import pytest

pytest.importorskip("PIL")
from tools import potato_views as views


def test_b_closeups():
    assert views.detail_camera("approach") == (views.PEEL, True)
    for phase in ("ready", "index", "pair", "hold", "align"):
        assert views.detail_camera(phase) == (views.SWAP, False)
    for phase in ("up", "down"):
        assert views.detail_camera(phase) == (views.CONTACT, True)
    assert views.PROFILE.el == 0 and views.TOP.el == -90
    assert views.TOP.height == 0.18 and views.PROFILE.height == 0.21


def test_review_index(tmp_path):
    for name in ("trace.npz", "motion.npz", "slices.npz", "report.json"):
        (tmp_path / name).write_bytes(b"placeholder")
    trace = dict(
        phase=np.repeat(["approach", "index", "pair", "down", "up"], 4),
        round=np.zeros(20),
        lift=np.zeros(20),
    )
    trace["lift"][7] = 0.25
    views.write_index(tmp_path, tmp_path, trace, np.array([15]), 4, 0.005)
    with (tmp_path / "frames.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert [int(r["sample"]) for r in rows] == [3, 7, 11, 15, 19]
    assert (rows[0]["pts_s"], rows[0]["sim_s"]) == ("0.000", "0.020")
    assert rows[1]["overlap"] == "1" and rows[1]["detail_guard_visible"] == "0"
    assert rows[2]["orange_nails"] == "middle+ring"
    assert [int(r["cuts_done"]) for r in rows] == [0, 0, 0, 1, 1]
    assert json.loads((tmp_path / "cameras.json").read_text())["fps"] == 50
