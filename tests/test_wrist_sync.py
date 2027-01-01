"""Controller and material point checks without any robot or real-time I/O."""

import numpy as np
import pytest

from tools.real.wrist_sync_sim import progress_scale
from tools.real.wrist_sync_review import surface_path


def test_feedback_limits_each_direction():
    assert progress_scale(0, 0) == 1
    assert progress_scale(0.9, 0) == 0
    assert progress_scale(0, 0.2) == 0
    assert progress_scale(0.69, 0) == pytest.approx(0.5)
    assert progress_scale(0, 0.12) == pytest.approx(0.5)
    assert progress_scale(0.69, 0.16) == pytest.approx(0.25)


def test_surface_marker_follows_deformation():
    rest = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    stretched = rest.copy()
    stretched[1, 0] += 0.4
    trace = np.stack((rest, stretched))
    face = np.array([[0, 1, 2]])
    track = surface_path(trace, face, [0.5, 0.25])
    np.testing.assert_allclose(track, [[0.5, 0.25, 0.0], [0.7, 0.25, 0.0]])
    with pytest.raises(ValueError):
        surface_path(trace, face, [2, 2])
