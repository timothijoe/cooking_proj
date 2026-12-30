"""Offline translation conventions for the right Wuji 2 hand."""
import unittest
import numpy as np
from cooking.sim2real.wrist_frames import (axes_for, SimPad, HAND_AXES, MODES,
                                           ABS_RY, pitch, UP)


class WristFramesTest(unittest.TestCase):
    def setUp(self):
        self.base = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])
        self.turn = pitch(UP, 60)
        self.hand = self.turn @ pitch([0., 1., 0.], 20.) @ HAND_AXES.T

    def test_alignment(self):
        body, wrist, level = [axes_for(k, self.base, self.hand) for k in MODES]
        np.testing.assert_allclose(body, np.eye(3))
        np.testing.assert_allclose(level, self.turn, atol=1e-12)
        self.assertAlmostEqual(wrist[2, 0], -np.sin(np.deg2rad(20.)))
        for mat in (body, wrist, level):
            np.testing.assert_allclose(mat.T @ mat, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(mat), 1.)

    def test_heading_lock_and_release(self):
        pad = SimPad()
        def push(hand, rb=True):
            return pad.tick('horizontal', rb, {ABS_RY: -1}, self.base, hand)
        step = push(self.hand)
        np.testing.assert_allclose(step, self.turn[:, 0]*.001)
        np.testing.assert_array_equal(push(HAND_AXES.T), step)
        with self.assertRaises(ValueError):
            pad.tick('body', True, {}, self.base, self.hand)
        np.testing.assert_array_equal(push(self.hand, False), np.zeros(3))
        np.testing.assert_allclose(push(HAND_AXES.T), [.001, 0., 0.])

    def test_vertical_rejected(self):
        with self.assertRaises(ValueError):
            axes_for('horizontal', self.base, pitch([0., 1., 0.], 90.) @ HAND_AXES.T)
