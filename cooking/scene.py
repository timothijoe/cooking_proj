"""Assemble the simulation in memory. Never edit the vendor XML on disk."""

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from .assets import HANDS, ROOT


@dataclass(frozen=True)
class Models:
    arm: Path = ROOT / "MarvinCCS/marvin_final_fixed.xml"
    hand: Path = HANDS / "wuji-description/hand2/hand2_beta2/body/mjcf/left_with_mount.xml"
    mount_pos: str = "-0.00030011 0.003 0.0665"
    mount_quat: str = "0 1 -1 0"


TABLE = 0.23
FINGERS = ("index_finger", "middle_finger", "ring_finger")
HOME = np.array([0.865, -1.025, -0.881, -1.523, 2.402, -0.228, 1.060])


def _source(path):
    if not path.is_file():
        raise FileNotFoundError(f"Missing MJCF {path}. Check ROBOTIC_UTILS or Models.")
    root = ET.parse(path).getroot()
    folder = path.parent / root.find("compiler").get("meshdir", "")
    for mesh in root.findall("asset/mesh"):
        mesh.set("file", str((folder / mesh.get("file")).resolve()))
    return root


def _kitchen(scene, height):
    if not 0.03 <= height <= 0.07:
        raise ValueError("Expected a potato height between 30 and 70 mm")
    world = scene.find("worldbody")
    ground = world.find("geom[@name='ground']")
    ground.attrib.pop("material")
    ground.set("rgba", ".115 .16 .19 1")
    ET.SubElement(scene.find("visual"), "global", offwidth="1280", offheight="720")
    ET.SubElement(scene.find("visual"), "quality", shadowsize="4096")
    ET.SubElement(world, "light", pos=".8 -.5 1.25", dir="-.4 .5 -1", diffuse=".45 .45 .45")
    ET.SubElement(world, "geom", type="box", pos=".44 0 .097", size=".23 .27 .097", rgba=".16 .22 .24 1")
    ET.SubElement(world, "geom", type="cylinder", pos="0 0 .15", size=".104 .15", rgba=".24 .32 .34 1")
    ET.SubElement(
        world,
        "geom",
        name="board",
        type="box",
        pos=f".44 0 {TABLE - 0.018}",
        size=".215 .25 .018",
        rgba=".61 .40 .24 1",
        friction="1.3 .01 .001",
    )
    add_potato(scene, height)


def add_potato(scene, height):
    """Shared flat-bottom stock for the original task and the material bench."""
    world = scene.find("worldbody")
    # Convex, slightly asymmetric dome with a planar cut face.
    theta = np.linspace(0, 2 * np.pi, 32, endpoint=False)
    vertices = []
    for a in np.linspace(-0.37, np.pi / 2, 13):
        r = np.cos(a) * (1 + 0.04 * np.sin(3 * theta))
        z = height * ((np.sin(a) + np.sin(0.37)) / (1 + np.sin(0.37)) - 0.5)
        vertices.extend(zip(0.062 * r * np.cos(theta), 0.075 * r * np.sin(theta), np.full(32, z)))
    mesh = " ".join(f"{v:.8f}" for v in np.ravel(vertices))
    ET.SubElement(scene.find("asset"), "mesh", name="potato", vertex=mesh)
    food = ET.SubElement(world, "body", name="potato", pos=f".433 0 {TABLE + height / 2 + 0.00005}")
    ET.SubElement(food, "freejoint")
    ET.SubElement(
        food,
        "geom",
        name="food",
        type="mesh",
        mesh="potato",
        mass=".21",
        friction="1.0 .005 .0001",
        solref=".005 1",
        rgba=".94 .69 .31 1",
    )


def assemble(models=Models(), *, dual=False, height=0.052):
    scene, hand = _source(models.arm), _source(models.hand)
    ET.SubElement(
        scene, "option", timestep=".002", integrator="implicitfast", cone="elliptic", impratio="5"
    )
    base = scene.find(".//body[@name='robot_base']")
    if not dual:
        base.remove(base.find("body[@name='right_link1']"))
    contact = hand.find("contact")
    scene.append(contact)
    actuators = scene.find("actuator")
    actuators.clear()
    for side in ("left", "right") if dual else ("left",):
        ET.SubElement(contact, "exclude", body1="robot_base", body2=f"{side}_link1")
        # Non-adjacent meshes overlap inside the wrist assembly.
        ET.SubElement(contact, "exclude", body1=f"{side}_link5", body2=f"{side}_link7")
        for i, kp in enumerate((8000, 8000, 6000, 5000, 3000, 2200, 1600), 1):
            name = f"{side}_joint{i}"
            joint = base.find(f".//joint[@name='{name}']")
            ET.SubElement(
                actuators,
                "position",
                name=name,
                joint=name,
                kp=str(kp),
                kv=str(kp * 0.026),
                ctrlrange=joint.get("range"),
                forcerange=joint.get("actuatorfrcrange"),
            )
    scene.find("asset").extend(hand.find("asset"))
    mount = hand.find("worldbody/body")
    mount.attrib.update(pos=models.mount_pos, quat=models.mount_quat)
    base.find(".//body[@name='left_link7']").append(mount)
    # Track a point on the rounded distal shell, close to the contact patch.
    for finger in FINGERS:
        distal = mount.find(f".//body[@name='l_{finger}_distal']")
        ET.SubElement(
            distal, "site", name=finger + "_pad", pos="0 .0072 -.026", size=".001", rgba="0 0 0 0"
        )
    for j in mount.iter("joint"):
        j.attrib.setdefault("armature", ".0002")
    for g in mount.iter("geom"):
        if g.get("group") == "1" and g.get("mesh", "").endswith("tip_sensor_frame"):
            g.set("rgba", ".12 .52 .58 1")
        if g.get("group") == "2":
            g.set("rgba", "0 0 0 0")
    actuators.extend(hand.find("actuator"))
    _kitchen(scene, height)
    return scene


def compile_scene(scene):
    return mj.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))


def build(models=Models(), *, dual=False, height=0.052):
    return compile_scene(assemble(models, dual=dual, height=height))
