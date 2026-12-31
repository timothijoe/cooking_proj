"""V5-B third profile. Only the shape and relative gains are shared with simulation."""
from functools import lru_cache

import numpy as np

from .hand_clearance import _vertical
from .poses import right_standard
from .poses.cplus import CPLUS_RAD
from .wuji_right import Model

SCALES = (.5, .25, .5)
OFFSETS_MM = (-2., 6., -1.5)


@lru_cache(maxsize=1)
def preset_delta():
    """Apply the same fixed bias to A and to every sample of both X strokes."""
    kin = Model()
    tcp = np.array(right_standard()['tcp_pose'])
    kin.toward_wrist, _ = _vertical(tcp[:3, :3], tcp[1, 3])
    q = np.array(CPLUS_RAD)
    delta = np.zeros_like(q)
    for j, mm in enumerate(OFFSETS_MM, 1):
        sl = slice(4*j, 4*j+4)
        delta[sl] = kin.step(j, q[sl], mm) - q[sl]
    delta.setflags(write=False)
    return delta


def goal():
    return np.asarray(CPLUS_RAD) + preset_delta()
