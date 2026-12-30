"""Offline M6Lite-750 and Wuji Hand 2 Beta2 right-hand bench."""

import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ..cutting.setup750 import KIT, RIGHT_HOME, arm, axes, glove_urdf, quat
from ..real.wuji_mount import LEGACY_MOUNT
from ..real.resources import MODEL, POSE
from ..robot import Chain, Robot
from ..scene import FINGERS, _source
from . import ASSETS
from .dynamics import foam_element

MOUNT = LEGACY_MOUNT  # Preserve the original sponge benchmark by default.
PALM = np.array([[-1.0, 0, 0], [0, 0, -1], [0, -1, 0]])
START = np.array([0.014, -0.158, 0.080])
COLORS = (".04 .74 .66 1", ".98 .54 .12 1", ".58 .42 .96 1")


def scene(*, flange_from_hand=MOUNT):
    root = ET.parse(ASSETS / "sponge.xml").getroot()
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "asset")
    ET.SubElement(root, "contact")
    root.find("default").extend(_source(KIT / "arms/right/mjcf/arm.xml").find("default"))
    world = root.find("worldbody")
    world.remove(world.find("body"))
    world.remove(world.find("include"))
    servos = root.find("actuator")
    servos.clear()
    tcp = arm(root, "right")
    base = world.find("body")
    rot = np.empty(9)
    mj.mju_quat2Mat(rot, np.fromstring(base.get("quat"), sep=" "))
    base.attrib.update(pos="-.23 -.66 .4", quat=quat(axes([0, 0, 90]) @ rot.reshape(3, 3)))
    for g in base.iter("geom"):
        if g.get("class") == "collision":
            g.attrib.update(contype="8", conaffinity="11")
    hand = glove_urdf(MODEL.with_name("right_with_mount.urdf"))
    # mj_saveLastXML may omit inferred STL types on a mesh cache hit.
    for mesh in hand.findall("asset/mesh"):
        if mesh.get("file").lower().endswith(".stl"):
            mesh.attrib.setdefault("content_type", "model/stl")
    root.find("asset").extend(hand.find("asset"))
    mount = hand.find("worldbody/body")
    mount.set("quat", quat(flange_from_hand))
    tcp.append(mount)
    for joint in mount.iter("joint"):
        joint.set("armature", ".0002")
        name = joint.get("name")
        ET.SubElement(
            servos, "position", name=name, joint=name, kp="5", kv=".1", ctrlrange=joint.get("range")
        )
    digits = ("thumb", *FINGERS, "pinky")
    digit_masks = {name: 16 << i for i, name in enumerate(digits)}
    all_digits = sum(digit_masks.values())
    for g in mount.iter("geom"):
        if g.get("group") == "1":
            name = g.get("mesh")
            color = ".73 .79 .85 1" if "proximal_abd" not in name else ".15 .2 .26 1"
            for finger, tint in zip(FINGERS, COLORS):
                if finger in name and name.endswith(("distal", "tip_sensor_frame")):
                    color = tint
            g.set("rgba", color)
        else:
            # Separate digit masks allow inter-finger, foam and table contacts.
            mask = next((bit for f, bit in digit_masks.items() if f in g.get("mesh")), 0)
            g.attrib.update(
                contype=str(1 | mask), conaffinity=str(2 | (all_digits ^ mask) if mask else 2), rgba="0 0 0 0"
            )
    world.append(foam_element())
    return ET.tostring(root, encoding="unicode")


class Planner(Robot):
    def __init__(self, m, *, palm=PALM):
        self.m = m
        self.palm = palm.copy()
        self.mount = np.empty((3, 3))
        mj.mju_quat2Mat(self.mount.ravel(), m.body("r_mount").quat)
        # IK and the recorded hand pose both assume this URDF joint order.
        joints = [f"right_joint{i}" for i in range(1, 8)]
        joints += [f"r_thumb_{j}" for j in ("cmc_flex", "cmc_abd", "mcp", "ip")]
        joints += [f"r_{f}_{j}" for f in (*FINGERS, "pinky") for j in ("mcp_flex", "mcp_abd", "pip", "dip")]
        if [m.joint(i).name for i in range(27)] != joints or not np.array_equal(
            m.actuator_trnid[:, 0], np.arange(27)
        ):
            raise ValueError("Unexpected arm or hand joint order")
        self.scratch = mj.MjData(m)
        self.arms = {"right": Chain(m, joints[:7])}
        self.tips = [m.body(f"r_{f}_tip").id for f in FINGERS]
        self.home = np.array(json.loads(POSE.read_text())["q_rad"])
        self.home[16] -= 0.18
        self.scratch.qpos[7:27] = self.home
        self.seed = RIGHT_HOME.copy()

    def solve(self, wrist, targets, follow=0.0):
        m, s = self.m, self.scratch
        self.seed = self.ik(wrist, self.palm @ self.mount.T, self.seed, "right")
        s.qpos[7:11] = self.home[:4] + follow * np.array([0, 0, -0.035, 0.05])
        s.qpos[23:27] = self.home[16:] + follow * np.array([-0.06, 0, 0.045, 0.065])
        jac = np.empty((3, m.nv))
        for _ in range(20):
            mj.mj_kinematics(m, s)
            err = targets - s.xpos[self.tips]
            if np.max(np.abs(err)) < 1e-6:
                return s.qpos[:27].copy()
            mj.mj_comPos(m, s)
            for i, tip in enumerate(self.tips):
                mj.mj_jacBody(m, s, jac, None, tip)
                joints = slice(11 + 4 * i, 15 + 4 * i)
                j = jac[:, joints]
                s.qpos[joints] += j.T @ np.linalg.solve(j @ j.T + 1e-6 * np.eye(3), err[i])
        raise ValueError("Finger IK failed")
