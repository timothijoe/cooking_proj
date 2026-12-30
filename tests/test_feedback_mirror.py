"""Offline, synthetic data only."""
import math
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

from cooking.sim2real.feedback import JOINTS, JointMirror, arm_frames, hand_angles
from ros2.arm_delta_cmd.arm_delta_cmd.sdk04 import Robot04, observed_arms_deg


def slot(q, err=0):
    return {"state": {"err": err}, "fb": {"fb_pos": q}, "cmd": {"joint_pos": [90]*7}}


def packet(**changes):
    p = dict(schema="omi-sdk04-feedback-v1", valid=True, host_ns=100, rt_frame=10,
             arm="B", q_deg=[-45]*7)
    return dict(p, **changes)


class FeedbackTest(unittest.TestCase):
    def test_same_snapshot_sdk04(self):
        a, b = slot([30]*7), slot([-45]*7)
        b["fb"].update({k: [0]*7 for k in ("fb_vel", "cmd_pos", "fb_ext_torque",
                                            "fb_sensor", "fb_gravity_torque")})
        b["fb"].update(base_force=[0]*6, flange_force=[0]*6)
        snapshots = iter([dict(frame_serial=77, arms=[a, b])])
        receiver = SimpleNamespace(_feedback_snapshot=lambda: next(snapshots), _user_feedback=lambda _: {})
        fb = Robot04.load_feedback(receiver, 1)
        self.assertEqual(fb["q_deg"], [-45]*7)
        self.assertEqual(fb["controller_cmd_deg"], [90]*7)
        rows = list(arm_frames(packet(**fb)))
        self.assertEqual([(k, seq) for k, _, seq, _ in rows], [("A", 77), ("B", 77)])
        np.testing.assert_allclose(rows[0][3], math.pi/6)
        np.testing.assert_allclose(rows[1][3], -math.pi/4)

    def test_dual(self):
        obs = observed_arms_deg({"arms": [slot([30]*7), slot([-45]*7)]})
        a, b = arm_frames(packet(observed_arms_deg=obs))
        self.assertEqual(a[:3], ("A", 100, 10))
        self.assertEqual(b[:3], ("B", 100, 10))
        np.testing.assert_allclose(a[3], math.pi/6)
        np.testing.assert_allclose(b[3], -math.pi/4)

    def test_unavailable_and_legacy(self):
        for bad in [slot([0]*7), slot([30]*7, 42), slot([math.nan]*7), slot([2]*6), {}]:
            obs = observed_arms_deg({"arms": [bad, slot([-45]*7)]})
            self.assertEqual(set(obs), {"B"})
        for obs in [None, {}, {"A": [0]*7}, {"A": [None]*7}, {"A": [math.inf]*7}]:
            self.assertEqual([r[0] for r in arm_frames(packet(observed_arms_deg=obs))], ["B"])
        for change in [dict(valid=False), dict(rt_frame=0), dict(control_fault=True), dict(host_ns="bad")]:
            self.assertFalse(list(arm_frames(packet(**change))))

    def test_hand_order(self):
        values = [i*.01 for i in range(20)]
        self.assertEqual(hand_angles("left", SimpleNamespace(position=values)), tuple(values))
        entries = [SimpleNamespace(nid=i+4, position=values[i]) for i in reversed(range(20))]
        frame = SimpleNamespace(joints=entries)
        self.assertEqual(hand_angles("right", frame, lambda n: n-4), tuple(values))
        entries[0] = entries[1]
        with self.assertRaises(ValueError):
            hand_angles("right", frame, lambda n: n-4)

    def test_timestamps_and_prior(self):
        xml = "".join(f'<body><joint name="{n}"/><geom size=".01"/></body>'
                      for names in JOINTS.values() for n in reversed(names))
        model = mj.MjModel.from_xml_string(
            f"<mujoco><worldbody>{xml}</worldbody><keyframe><key/></keyframe></mujoco>")
        data = mj.MjData(model)
        m = JointMirror(model)
        for key, names in JOINTS.items():
            q = np.arange(len(names))*.01
            self.assertTrue(m.accept(key, 100, 5, q))
            self.assertFalse(m.accept(key, 99, 6, q))
            self.assertFalse(m.accept(key, 101, 5, q))
            self.assertTrue(m.accept(key, 200, 6, q+1))
        self.assertFalse(m.apply(model, data, 99))
        self.assertEqual(set(m.apply(model, data, 150)), set(JOINTS))
        for names in JOINTS.values():
            for j, name in enumerate(names):
                self.assertAlmostEqual(data.joint(name).qpos[0], j*.01)
        self.assertFalse(m.apply(model, data, 50_000_201))
        np.testing.assert_array_equal(data.qpos, m.prior)

    def test_pair_arms_without_using_future_feedback(self):
        xml = "".join(f'<body><joint name="{n}"/><geom size=".01"/></body>'
                      for names in JOINTS.values() for n in names)
        model = mj.MjModel.from_xml_string(
            f"<mujoco><worldbody>{xml}</worldbody><keyframe><key/></keyframe></mujoco>")
        data = mj.MjData(model)
        m = JointMirror(model, pair_arms=True)
        for side, t, seq in [("B", 90, 4), ("A", 100, 5), ("B", 105, 5),
                             ("B", 110, 6), ("A", 120, 7), ("B", 125, 7)]:
            m.accept(side, t, seq, [seq/10]*7)
        self.assertEqual(set(m.apply(model, data, 102)), {"B"})
        for t, expected in [(115, 5), (122, 5), (126, 7)]:
            used = m.apply(model, data, t)
            self.assertEqual([used[s]["seq"] for s in ("A", "B")], [expected]*2)
