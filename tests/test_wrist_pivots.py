import unittest
import numpy as np

from cooking.sim2real.wrist_pivots import ACTIONS, HZ, pitch, rotations, target


class PivotTest(unittest.TestCase):
    def test_axis_order_and_input(self):
        for (_, key, sign), expected in zip(ACTIONS, np.eye(3)[[1, 0, 2]], strict=True):
            axis, sequence = rotations(key, sign)
            np.testing.assert_allclose(axis, expected)
            np.testing.assert_allclose(sequence[::HZ], [0, 10, 0, -10, 0])
            np.testing.assert_allclose(abs(np.diff(sequence)), 10 / HZ)

    def test_rigid_tip_and_wrist(self):
        wrist = np.array([.2, .1, .3])
        tip = np.array([.07, .15, .12])
        palm = pitch([0, 0, 1], 36.)
        local = palm.T @ (tip - wrist)
        for axis in np.eye(3):
            for angle in (-10., 0., 10.):
                rot = pitch(axis, angle)
                w1, r1 = target(wrist, palm, wrist, rot)
                w2, r2 = target(wrist, palm, tip, rot)
                np.testing.assert_allclose(w1, wrist)
                np.testing.assert_allclose(w2 + r2 @ local, tip)
                np.testing.assert_allclose(r1, r2)
                np.testing.assert_allclose(w1 + r1 @ local - tip, wrist - w2, atol=1e-12)
