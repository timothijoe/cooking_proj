import itertools

import numpy as np
import pytest

from cooking.food.catalog import load_catalog

pytest.importorskip("scipy")
from cooking.food_v3.contact import Contact, hull_planes, underside
from cooking.food_v3.trial import config


def sample():
    return Contact(
        [0.038, 0.028, 0.0256], load_catalog()["tofu_block"], {**config(), "grid": [10, 8, 6]}
    )


def test_ray_and_contact():
    v = np.array(list(itertools.product([-0.005, 0.005], repeat=3)))
    xy = np.array([[0.0, 0.0], [0.004, 0.0], [0.006, 0.0]])
    low = underside(hull_planes(v), np.eye(3), np.array([0.0, 0.0, 0.020]), xy)
    np.testing.assert_allclose(low[:2], 0.015)
    assert np.isinf(low[2])
    b = sample()
    d = np.full((3, len(b.xy)), -np.inf)
    for i, idx in enumerate([22, 49, 76]):
        d[i, idx] = 0.0004
    forces, _ = b.solve(d, 0.002)
    assert np.all(forces > 0)
    assert np.allclose(forces[[0, 2]], forces[0])
    u = b.field()
    assert not u[b.points[:, 2] == 0].any() and u[:, 2].min() < 0
    unload, _ = b.solve(np.full_like(d, -np.inf), 0.002)
    assert not unload.any() and u[:, 2].min() < b.field()[:, 2].min() < 0


def test_support_changes_friction_limit():
    center = np.zeros((3, 2))
    b = sample()
    for _ in range(50):
        b.planar(np.zeros(3), center, center, 0.002, 0.085)
    assert b.q[1] > 0
    b = sample()
    for _ in range(50):
        b.planar(np.full(3, 0.019), center, center, 0.002, 0.085)
    assert np.all(b.q == 0)
    shear = b.planar(np.full(3, 0.019), center, np.ones((3, 2)), 0.002, 0.0)
    np.testing.assert_allclose(np.linalg.norm(shear, axis=1), 0.019 * b.config["glove_mu"])


def test_configuration():
    cfg = config()
    with pytest.raises(ValueError):
        Contact([0.038, 0.028, 0.0256], load_catalog()["tofu_block"], {**cfg, "grid": [0, 4, 5]})
