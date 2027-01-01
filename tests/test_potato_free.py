"""Offline free-stock geometry and diagnostic isolation."""

import numpy as np
import pytest

pytest.importorskip("scipy")
from scipy.spatial.transform import Rotation
from tools.potato_cut import HIGH, SupportLost, check_frame
from tools.potato_free import local_plane, rotation


def test_material_plane_follows_translated_and_turned_stock():
    R = Rotation.from_euler("xyz", [8, 2, 30], degrees=True)
    origin = np.array([0.003, -0.002, 0.001])
    pose = np.r_[origin, np.roll(R.as_quat(), 1)]
    n, s = local_plane(pose, -0.016)
    world = np.array([[0, -0.016, 0], [0.03, -0.016, 0.02], [-0.014, -0.016, 0.04]])
    np.testing.assert_allclose(((world - origin) @ rotation(pose[3:])) @ n, s, atol=1e-12)
    np.testing.assert_allclose(np.linalg.norm(n), 1.0)


def test_audit_cannot_mask_blade_load_or_drag():
    weak = np.zeros((10, 4))
    with pytest.raises(SupportLost):
        check_frame("outer", 50, weak, 7, HIGH)
    for col, reason in [(3, "not clear"), (0, "dragged")]:
        bad = weak.copy()
        bad[3, col] = 0.5
        with pytest.raises(ValueError, match=reason) as err:
            check_frame("outer", 50, bad, 7, HIGH)
        assert not isinstance(err.value, SupportLost)


def test_all_slices_use_original_radial_frame():
    pytest.importorskip("PIL")
    from tools.potato_peel import radial

    cloud = np.array([[0.01, 0.02, 0.04], [0.02, 0.03, 0.04], [0.01, 0.01, 0.02]])
    np.testing.assert_allclose(radial(cloud)[1:], radial(cloud[1:]))
