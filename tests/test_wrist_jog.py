from types import SimpleNamespace
import unittest
from unittest.mock import patch
import mujoco as mj
import numpy as np

from cooking.real.gamepad_control import ABS_RX, ABS_RY, BTN_TR
from cooking.sim2real.wrist_frames import HAND_AXES, UP, pitch
from cooking.sim2real.wrist_jog import Jog, Trigger, step_vector


class WristJogTest(unittest.TestCase):
    def test_projection_uses_new_pose(self):
        for yaw in [0., 72., -123.]:
            for tilt in [-20., 65.]:
                turn = pitch(UP, yaw)
                palm = turn @ pitch([0., 1., 0.], tilt) @ HAND_AXES.T
                for sign in [-1, 1]:
                    np.testing.assert_allclose(step_vector(palm, sign),
                                               sign*.003*turn[:, 0], atol=1e-12)
        with self.assertRaises(ValueError):
            step_vector(pitch([0., 1., 0.], 90.) @ HAND_AXES.T, 1)

    def test_neutral_and_no_queue(self):
        gate = Trigger()
        values = [1, 0, .4, .7, .7, 1., -1., 0., -1., -1., 0., 1.]
        self.assertEqual([gate.tick(axis, i == 8) for i, axis in enumerate(values)],
                         [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1])

    def test_gamepad(self):
        gate = Trigger()
        def sample(rb, y=0., x=0., connected=True, events=()):
            pad = SimpleNamespace(axes={ABS_RY:y, ABS_RX:x}, buttons={BTN_TR:rb},
                                  button_events=events, poll=lambda: connected)
            return gate.gamepad(pad, False)
        self.assertEqual(sample(True, -1), (0, False))
        self.assertEqual(sample(False), (0, False))
        self.assertEqual(sample(True), (0, True))
        self.assertEqual(sample(True, -1), (1, True))
        self.assertEqual(sample(True, -1), (0, True))
        sample(True)
        self.assertEqual(sample(True, 1), (-1, True))
        self.assertEqual(sample(True, connected=False), (0, False))
        self.assertEqual(sample(True), (0, False))
        sample(False)
        sample(True)
        self.assertEqual(sample(True, -1, .5), (0, False))
        sample(False)
        sample(True)
        self.assertEqual(sample(True, events=[(BTN_TR, False, False)]), (0, False))

    def test_cancel_freezes_pose_and_next_step_uses_current_start(self):
        # A movable wrist fixture keeps this test independent of the local V6
        # scene and its newer MuJoCo integrator. --check exercises the full arm.
        model = mj.MjModel.from_xml_string("""
        <mujoco>
          <default><joint armature=".01"/></default>
          <worldbody>
            <body name="Base_R">
              <joint type="slide" axis="1 0 0" range="-1 1"/>
              <joint type="slide" axis="0 1 0" range="-1 1"/>
              <joint type="slide" axis="0 0 1" range="-1 1"/>
              <geom type="sphere" size=".01"/>
              <body name="r_mount" euler="0 -70 0">
                <joint axis="1 0 0" range="-90 90"/>
                <joint axis="0 1 0" range="-90 90"/>
                <joint axis="0 0 1" range="-90 90"/>
                <joint axis="1 0 0" range="-90 90"/>
                <geom type="sphere" size=".01"/>
              </body>
            </body>
          </worldbody>
        </mujoco>""")
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        with patch('cooking.sim2real.wrist_jog.scene', return_value=(model, data)):
            jog = Jog()
        jog.update(0., 1)
        jog.update(.3)
        self.assertTrue(jog.busy)
        np.testing.assert_allclose(jog.offset, 1.5*jog.heading, atol=1e-5)
        jog.update(.4, enabled=False)
        self.assertFalse(jog.busy)
        jog.update(1.)
        np.testing.assert_allclose(jog.offset, 1.5*jog.heading, atol=1e-5)
        jog.update(2., -1)
        jog.update(3.)
        np.testing.assert_allclose(jog.offset, -1.5*jog.heading, atol=1e-5)
