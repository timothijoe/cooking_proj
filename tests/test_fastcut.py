"""Headless fast-cut checks which don't import the optional Isaac SDK."""

from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.cutting.geometry import ellipsoid
from cooking.fastcut.batch_state import BatchBodyState
from cooking.fastcut.registry import Piece, Registry


def test_finite_sweep_and_parallel_split():
    mesh = ellipsoid(rings=10, segments=16, radii=(0.008, 0.02, 0.013))
    registry = Registry(mesh)
    for index, x in enumerate([0.03, 0.35], 1):
        p = Piece(f"/World/Food{index}", mesh)
        p.position[0] += x
        registry.pieces[p.name] = p
    registry.initial_volume *= 3
    registry.counter = 2
    untouched = registry.pieces["/World/Food2"]
    selected = registry.query([0, 1, 0], 0.001, half_width=0.06)
    assert selected == ["/World/Food0", "/World/Food1"]
    requests = [
        {"name": name, "normal": [0, 1, 0], "offset": 0.001, "half_width": 0.06} for name in selected
    ]
    with ThreadPoolExecutor(2) as pool:
        with pytest.raises(ValueError, match="only once"):
            registry.cut_many(requests + requests, pool)
        results = registry.cut_many(requests, pool)
    assert [r["source"] for r in results] == selected
    assert all(r["complete"] for r in results)
    assert registry.pieces[untouched.name] is untouched
    check = registry.validate()
    assert check["pieces"] == 5 and check["closed"] and check["positive_inertia"]
    assert check["volume_error"] < 1e-6


def test_batch_read_owns_memory_and_invalidates():
    poses = np.zeros((1, 7))
    view = SimpleNamespace(
        prim_paths=["a"], get_transforms=lambda: poses, get_velocities=lambda: np.zeros((1, 6))
    )
    reader = BatchBodyState(lambda: SimpleNamespace(create_rigid_body_view=lambda _: view), "*")
    previous = reader.read(["a"])
    poses[0, 0] = 1
    assert reader.read(["a"])["a"][0][0] == 1 and previous["a"][0][0] == 0
    assert reader.rebuilds == 1
    reader.invalidate()
    view.prim_paths = ["b"]
    assert "b" in reader.read(["b"]) and reader.rebuilds == 2
    with pytest.raises(RuntimeError, match="membership"):
        reader.read(["a"])
    poses[0, 0] = np.nan
    with pytest.raises(RuntimeError, match="Nonfinite"):
        reader.read(["b"])
