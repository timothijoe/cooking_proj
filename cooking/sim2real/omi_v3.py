"""Offline OMI V3 wrist and finger references, no ROS or SDK imports."""
import json

import numpy as np

from ros2.arm_delta_cmd.arm_delta_cmd import wrist_step
from cooking.real import wuji_cycle as cycle, wuji_jog as jog
from cooking.real.resources import POSE
from cooking.real.wuji_mount import palm_rotation
from cooking.real.wuji_right import Model

# Upstream test_wuji_cycle, SDK orientation sample 1798525297819756547.
# The independent archived finger pose is NOT a synchronous measurement.
ROTATION = np.array([[.00264988, .95136937, .30804108],
                     [.99999228, -.00341481, .00194416],
                     [.00290152, .30803355, -.95137107]])
WORLD = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])
HZ = 200
HOLD = round(.3 * HZ)
MAIN = round(cycle.WALK_SECONDS * HZ)
DIP = round(cycle.DIP_SECONDS * HZ)
TICKS = MAIN + 2 * DIP + HOLD


def fixture(prepared=False):
    q = np.asarray(json.loads(POSE.read_text())['q_rad']).reshape(20)
    if prepared:
        # Simulation-only setup to bring the pad surfaces to the same plane.
        # Do not substitute these angles for live feedback.
        model = Model()
        model.toward_wrist = palm_rotation(ROTATION).T @ [0, 1, 0]
        for finger, mm in [(1, 2.8), (3, -3.4)]:
            sl = slice(4*finger, 4*finger+4)
            q[sl] = model.step(finger, q[sl], mm)
        q[16] -= .18  # same little finger clearance as the sponge bench
    return q


def references(q, rotation=ROTATION, rounds=2):
    """Ideal 200 Hz feedback from the receiver's finite step, no device session."""
    if rounds < 1 or wrist_step.WALK_SECONDS != cycle.WALK_SECONDS:
        raise ValueError("Check round count and sender/receiver duration")
    paths = cycle.paths(q, rotation)
    target = q.copy()
    # Exercise the feedback branch of the pure state machine. Only the in-memory
    # receiver below consumes its output. No transport or device is constructed.
    walk = cycle.Walk(True, rotation)
    receiver = wrist_step.ZStep()
    pose = np.eye(4)
    pose[:3, :3] = rotation
    feedback = dict(tcp_pose=pose, reference_tcp_pose=pose,
                    envelope_anchor_mm=[0, 0, 0], envelope_radius_mm=100.)
    offset = np.zeros(3)
    fingers, wrist = [target.copy()], [offset.copy()]
    for step, key in enumerate([jog.INDEX, jog.PAIR] * rounds):
        now = 1 + step * TICKS / HZ
        walk.tick(set(), set(), now, feedback)
        _, request = walk.tick({key}, {key}, now, feedback)
        if walk.key != key or not receiver.accept(walk.tag, request * 1000, HZ, False):
            raise ValueError("Wrist request rejected")
        for i in range(1, TICKS + 1):
            if receiver.left:
                position = offset + receiver.translation()
                pose[:3, 3] = position
                feedback.update(walk_tag=receiver.tag, walk_phase=1 - receiver.left / receiver.count)
                if not receiver.left:
                    feedback['z_step_done'] = receiver.tag
            t = now + i / HZ
            walk.tick(set(), set(), t, feedback)
            reached = cycle.interpolate(target, paths[key], walk.finger_phase(t))
            fingers.append(target.copy())
            wrist.append(position)
            if i > TICKS - HOLD and not reached:
                raise ValueError("Nominal settling window missed")
        walk.settled = True  # Ideal hand feedback after the nominal hold
        walk.tick(set(), set(), t, feedback)
        if walk.key is not None:
            raise ValueError("Step did not complete")
        offset = position
    return np.asarray(wrist) @ WORLD.T * .001, np.asarray(fingers)
