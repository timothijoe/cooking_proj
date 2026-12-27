"""M6Lite-750 DexHand arms, Wuji 2.2 gloved URDF and Wuji 1 right hand."""

import json
import struct
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from ..assets import ROOT
from ..regrasp import Regrasp
from ..robot import Chain
from ..scene import FINGERS, TABLE, _kitchen, _source, compile_scene
from .dual import Slicer, prepare_stock
from .geometry import Section, plane_frame
from .stock import numbers

KIT = ROOT / "m6lite750"
GLOVE = KIT / "wuji_hand2_2_description"
# The right palm flexion side is +X in the Wuji 1 model. Keep it facing down.
PALM_RPY_DEG = (-34.0, -47.0, 10.0)
MOUNT_TWIST_DEG = 0.0
BASE = np.array([-0.15272336806713363, 0.3402986321173732, 0.6302683387600414])
SHOULDER_OFFSET = 0.04000004333342752
YAW = -34.22043153742395


def axes(degrees):
    """Yaw, roll, then pitch in the rotated tool frame (Z-X-Y)."""
    roll, pitch, yaw = np.radians(degrees)
    a, b, c = np.cos([roll, pitch, yaw])
    x, y, z = np.sin([roll, pitch, yaw])
    return (
        np.array([[c, -z, 0.0], [z, c, 0.0], [0.0, 0.0, 1.0]])
        @ np.array([[1.0, 0.0, 0.0], [0.0, a, -x], [0.0, x, a]])
        @ np.array([[b, 0.0, y], [0.0, 1.0, 0.0], [-y, 0.0, b]])
    )


TORSO = axes([0, 0, YAW])
LATERAL = TORSO[:, 1]
PALM = axes(PALM_RPY_DEG) @ np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
KNIFE = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
MOUNT = axes([0, 0, MOUNT_TWIST_DEG])
TCP = PALM @ MOUNT.T
GRASP = np.array([0.025, 0.0, 0.074])
HANDLE = np.array([0.043, -0.014, 0.0])
EDGE = np.array([0.19425, -0.084525, 0.0])
OFFSET = PALM @ GRASP + KNIFE @ (EDGE - HANDLE)


def quat(matrix):
    q = np.empty(4)
    mj.mju_mat2Quat(q, matrix.ravel())
    return numbers(q)


def glove_urdf(path=None):
    """Use URDF kinematics, inertia and geometry. MJCF only supplies servo gains."""
    path = Path(path) if path is not None else GLOVE / "urdf/left_with_glove.urdf"
    robot = ET.parse(path).getroot()
    extension = robot.find("mujoco")
    if extension is None: extension = ET.SubElement(robot, "mujoco")
    compiler = extension.find("compiler")
    if compiler is None: compiler = ET.SubElement(extension, "compiler")
    compiler.attrib.update(discardvisual="false", fusestatic="false", strippath="false", balanceinertia="true")
    compiler.attrib.pop("meshdir", None)
    for mesh in robot.iter("mesh"):
        mesh.set("filename", str((path.parent / mesh.get("filename")).resolve()))
    model = mj.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"))
    with tempfile.TemporaryDirectory() as tmp:
        file = Path(tmp) / "glove.xml"
        mj.mj_saveLastXML(str(file), model)
        return ET.parse(file).getroot()


def arm(root, side):
    src = _source(KIT / "arms" / side / "mjcf/arm.xml")
    if side == "left":
        root.append(src.find("default"))
    assets = root.find("asset")
    assets.extend(src.findall("asset/mesh"))
    base = src.find("worldbody/body")
    sign = 1 if side == "left" else -1
    axis = TORSO @ np.array([[1.0, 0.0, 0.0], [0.0, 0.0, sign], [0.0, -sign, 0.0]])
    base.attrib.update(pos=numbers(BASE + sign * SHOULDER_OFFSET * LATERAL), quat=quat(axis))
    for geom in base.iter("geom"):
        if geom.get("class") == "collision":
            geom.set("rgba", "0 0 0 0")
        else:
            geom.set("rgba", ".80 .84 .86 1" if "Link7" not in geom.get("name") else ".2 .25 .28 1")
    for i, (j, a, k) in enumerate(
        zip(
            base.iter("joint"),
            src.find("actuator"),
            (4500, 4800, 3400, 3000, 1200, 900, 750),
            strict=True,
        ),
        1,
    ):
        name = f"{side}_joint{i}"
        j.set("name", name)
        a.attrib.update(name=name, joint=name, kp=str(k), kv=str(k * 0.024))
        root.find("actuator").append(a)
    tcp = base.find(f".//body[@name='TCP_Link_{side[0].upper()}']")
    tcp.set("name", side + "_link7")
    root.find("worldbody").append(base)
    root.find("contact").extend(src.find("contact"))
    # The CAD collision envelopes overlap inside the coaxial wrist.
    letter = side[0].upper()
    ET.SubElement(root.find("contact"), "exclude", body1=f"Link5_{letter}", body2=f"Link7_{letter}")
    return tcp


def left_hand(root, tcp, *, factory_armature=False):
    source = glove_urdf()
    mount = source.find("worldbody/body")
    mount.set("quat", "0 1 -1 0")
    tcp.append(mount)
    root.find("asset").extend(source.find("asset"))
    reference = mj.MjModel.from_xml_path(str(GLOVE / "mjcf/left_with_glove.xml")) if factory_armature else None
    for j in mount.iter("joint"):
        armature = reference.dof_armature[reference.jnt_dofadr[reference.joint(j.get("name")).id]] if reference else .0002
        j.set("armature", str(armature))
    for g in mount.iter("geom"):
        if g.get("contype") == "0":
            name = g.get("mesh", "")
            color = ".12 .29 .33 1" if name.endswith("_cover") else ".07 .09 .11 1"
            if "nail_cap" in name:
                color = ".76 .8 .8 1"
            g.set("rgba", color)
        else:
            g.attrib.update(contype="32", conaffinity="3", rgba="0 0 0 0")
    servo = ET.parse(GLOVE / "mjcf/left_with_glove.xml").find("actuator")
    root.find("actuator").extend(servo)
    for f in FINGERS:
        distal = mount.find(f".//body[@name='l_{f}_distal']")
        tip = distal.find(f"body[@name='l_{f}_tip']")
        ET.SubElement(tip, "site", name=f"l_{f}_tip", size=".001", rgba="0 0 0 0")
        ET.SubElement(distal, "site", name=f + "_pad", pos="0 .0072 -.026", size=".001", rgba="0 0 0 0")
    finger = mount.find(".//body[@name='l_middle_finger_middle']")
    ET.SubElement(
        root.find("asset"),
        "mesh",
        name="guard",
        file=str(KIT / "finger_guard/finger_guard_mm.stl"),
        scale=".0012 .001 .0012",
    )
    guard = ET.SubElement(finger, "body", name="l_finger_guard", pos="0 .013 -.009", quat="1 1 0 0")
    ET.SubElement(
        guard,
        "geom",
        name="shield",
        type="mesh",
        mesh="guard",
        mass=".011",
        rgba=".58 .75 .8 1",
        contype="16",
        conaffinity="3",
    )


def right_hand(root, tcp, *, from_urdf=False):
    src = _source(KIT / "wuji1/mjcf/right.xml")
    if from_urdf:
        imported = glove_urdf(KIT / "wuji1/urdf/right.urdf")
        imported.append(src.find("actuator"))
        if src.find("contact") is not None: imported.append(src.find("contact"))
        src = imported
    palm = src.find("worldbody/body")
    palm.set("quat", quat(MOUNT))
    tcp.append(palm)
    root.find("asset").extend(src.find("asset"))
    for j in palm.iter("joint"):
        j.attrib.setdefault("armature", ".0002")
    for b in palm.iter("body"):
        for g in b.findall("geom"):
            if g.get("group") == "1":
                g.set("rgba", ".83 .85 .86 1")
            else:
                # Keep neighbouring fingers and the handle in contact. The MCP base
                # overlaps its own palm housing in the imported convex meshes.
                name = b.get("name")
                if name == "right_palm_link":
                    g.attrib.update(contype="128", conaffinity="11", rgba="0 0 0 0")
                else:
                    mask = 75 if name.endswith(("link1", "link2")) else 203
                    g.attrib.update(contype="64", conaffinity=str(mask), rgba="0 0 0 0")
    for a in src.find("actuator"):
        a.attrib.update(kp="1.4", kv=".034")
        root.find("actuator").append(a)
    if src.find("contact") is not None:
        root.find("contact").extend(src.find("contact"))
    # Prescribed grasp: tool fixed to palm, fingers close on the handle proxy.
    transform = PALM.T @ KNIFE
    tool = ET.SubElement(
        palm, "body", name="cleaver", pos=numbers(GRASP - transform @ HANDLE), quat=quat(transform)
    )
    ET.SubElement(
        tool,
        "geom",
        name="grip",
        type="box",
        size=".051 .013 .0105",
        pos=".057 -.014 0",
        contype="8",
        conaffinity="0",
        mass=".095",
        rgba="0 0 0 0",
    )
    # Use the actual curved steel section for blade contacts, excluding the wood and pins.
    facets = np.fromfile(
        KIT / "cleaver/cleaver_mm.stl",
        offset=84,
        dtype=[("normal", "<f4", 3), ("xyz", "<f4", 9), ("attr", "<u2")],
    )
    points = np.unique(facets["xyz"].reshape(-1, 3), axis=0)
    steel = points[(points[:, 0] >= 103) & (np.abs(points[:, 2]) <= 3)].astype(float) * 0.001
    edge = steel[steel[:, 1] == steel[:, 1].min()].mean(axis=0)
    if not np.allclose(edge, EDGE, atol=1e-6):
        raise ValueError("Unexpected edge datum for the V1 cleaver")
    ET.SubElement(root.find("asset"), "mesh", name="steel_hull", vertex=numbers(steel))
    ET.SubElement(
        tool,
        "geom",
        name="blade",
        type="mesh",
        mesh="steel_hull",
        mass=".205",
        rgba="0 0 0 0",
        contype="1",
        conaffinity="49",
        solref=".005 1",
    )
    ET.SubElement(tool, "site", name="edge", pos=numbers(EDGE), size=".001", rgba="0 0 0 0")
    ET.SubElement(root.find("contact"), "exclude", body1="cleaver", body2="potato")
    add_cleaver(root, tool)


def add_cleaver(root, tool):
    # Convert the supplied binary glTF triangles and its two textures to MJCF resources.
    raw = (KIT / "cleaver/cleaver.glb").read_bytes()
    length = struct.unpack_from("<I", raw, 12)[0]
    doc = json.loads(raw[20 : 20 + length])

    def view(i):
        v = doc["bufferViews"][i]
        start = 28 + length + v.get("byteOffset", 0)
        return raw[start : start + v["byteLength"]]

    def array(i):
        a = doc["accessors"][i]
        return np.frombuffer(
            view(a["bufferView"]), {5126: "<f4", 5123: "<u2", 5125: "<u4"}[a["componentType"]]
        ).reshape(a["count"], -1)

    folder = KIT / "cleaver" / "mjcf"
    folder.mkdir(exist_ok=True)
    asset = root.find("asset")
    for i, image in enumerate(doc["images"]):
        file = folder / f"finish{i}.png"
        if not file.exists():
            file.write_bytes(view(image["bufferView"]))
        ET.SubElement(asset, "texture", name=f"finish{i}", type="2d", file=str(file))
    for i, part in enumerate(doc["meshes"][0]["primitives"]):
        key = f"knife_part{i}"
        attr = part["attributes"]
        pbr = doc["materials"][part["material"]]["pbrMetallicRoughness"]
        mat = ET.SubElement(asset, "material", name=key, specular=".4", shininess=".48")
        if "baseColorTexture" in pbr:
            mat.set("texture", f"finish{pbr['baseColorTexture']['index']}")
        else:
            mat.set("rgba", numbers(pbr["baseColorFactor"]))
        file = folder / (key + ".obj")
        if not file.exists():
            with file.open("w") as stream:
                for p in array(attr["POSITION"]):
                    print("v", *p, file=stream)
                for n in array(attr["NORMAL"]):
                    print("vn", *n, file=stream)
                for u, v in array(attr["TEXCOORD_0"]):
                    print("vt", u, 1 - v, file=stream)
                for face in array(part["indices"]).reshape(-1, 3) + 1:
                    print("f", *[f"{n}/{n}/{n}" for n in face], file=stream)
        ET.SubElement(asset, "mesh", name=key, file=str(file), inertia="shell")
        ET.SubElement(
            tool, "geom", type="mesh", mesh=key, material=key, contype="0", conaffinity="0", density="0"
        )


def scene750(height, *, hand_model="legacy", factory_armature=False):
    root = ET.fromstring("""<mujoco model="M6Lite 750 | Wuji 2.2 + Wuji 1">
    <compiler angle="radian" autolimits="true" balanceinertia="true"/>
    <option timestep=".002" integrator="implicitfast" cone="elliptic"/>
    <visual><headlight ambient=".4 .4 .4" diffuse=".55 .55 .55" specular=".35 .35 .35"/></visual>
    <asset><material name="floor"/></asset>
    <worldbody>
      <geom name="ground" type="plane" size="2 2 .05" material="floor"/>
      <geom name="column" type="box" pos="0 0 0" size=".055 .059 .125" rgba=".24 .32 .34 1"/>
    </worldbody>
    <contact/><actuator/></mujoco>""")
    if hand_model not in ("legacy", "urdf"):
        raise ValueError("Unknown hand model variant")
    left_hand(root, arm(root, "left"), factory_armature=factory_armature)
    right_hand(root, arm(root, "right"), from_urdf=hand_model == "urdf")
    _kitchen(root, height)
    world = root.find("worldbody")
    world.find("geom[@type='cylinder']").set("pos", numbers([*BASE[:2], 0.15]))
    world.find("geom[@name='column']").attrib.update(
        pos=numbers([*BASE[:2], (BASE[2] + 0.3) / 2]),
        quat=quat(TORSO),
        size=numbers([0.055, SHOULDER_OFFSET, (BASE[2] - 0.3) / 2]),
    )
    prepare_stock(root)
    return root


LEFT_HOME = np.array(
    [
        0.26068425147574154,
        -1.2064941673485676,
        0.3957190027815447,
        -0.8826735654038393,
        1.523580391761704,
        0.47523499295768246,
        0.43292820368995155,
    ]
)
RIGHT_HOME = np.array(
    [
        -0.21300074973890756,
        -1.1135067583004332,
        -0.15630862553687697,
        -1.528408483222419,
        -0.7289920976996125,
        0.4194619269733087,
        0.7182412419999451,
    ]
)
CLOSE = np.radians([40, 35, 22, 13, 51, 5, 79, 61, 65, 0, 86, 62, 64, -5, 86, 60, 78, -3, 87, 82])


class Slicer750(Slicer):
    def build(self, models, *, height, dual):
        self.root = scene750(height)
        return compile_scene(self.root)

    def make_task(self):
        task = Regrasp(self, home=LEFT_HOME, segments=3)
        self.min_elbow_outward = np.full(2, np.inf)
        self.max_palm_z = -1.0
        self.min_grasp_fingers = 5
        self.grasp = Chain(
            self.m, [f"right_finger{i}_joint{j}" for i in range(1, 6) for j in range(1, 5)]
        )
        self.d.qpos[self.grasp.q] = self.grasp.check(
            np.radians([40, 5, 24, 12, 53, 6, 79, 57, 57, -2, 77, 55, 48, -5, 83, 60, 25, -6, 84, 55])
        )
        self.targets[self.grasp.u] = CLOSE
        return task

    def solve(self, y, z, seed):
        return self.ik(
            np.array([0.433, y, z]) - OFFSET, TCP, self.q if hasattr(self, "q") else RIGHT_HOME, "right"
        )

    def finish_descent(self):
        # Keep the existing traversal threshold. Correct only remaining tracking error.
        for i in range(20):
            edge = self.d.site("edge").xpos
            mesh = self.world()
            bottom = Section(mesh.vertices, mesh.triangles, plane_frame([0, 1, 0]), edge[1]).lower
            if edge[2] <= bottom + 0.00068:
                return
            if edge[2] < TABLE - 0.00035:
                raise RuntimeError("Blade below board tolerance")
            self.advance(self.y, TABLE + 0.00015 - min(0.00075, (i + 1) * 0.00005))
            yield "CUT_DOWN"

    def elbow_offsets(self):
        shoulders = self.d.body
        return np.array(
            [
                (shoulders("Link4_L").xpos - shoulders("Link1_L").xpos) @ LATERAL,
                (shoulders("Link1_R").xpos - shoulders("Link4_R").xpos) @ LATERAL,
            ]
        )

    def palm_normal(self):
        # Wrist -> index MCP crossed with wrist -> little MCP, for the right hand.
        wrist = self.d.body("right_palm_link").xpos
        index = self.d.body("right_finger2_link1").xpos
        little = self.d.body("right_finger5_link1").xpos
        normal = np.cross(index - wrist, little - wrist)
        return normal / np.linalg.norm(normal)

    def before_step(self):
        margins = self.elbow_offsets()
        self.min_elbow_outward = np.minimum(self.min_elbow_outward, margins)
        if min(margins) < 0.04:
            raise RuntimeError("Elbow crossed the outward margin")
        super().before_step()

    def motion(self, cycles):
        return super().run(cycles)

    def run(self, cycles=3):
        for phase in self.motion(cycles):
            self.max_palm_z = max(self.max_palm_z, float(self.palm_normal()[2]))
            if self.max_palm_z > -0.35:
                raise RuntimeError("Palm rotated away from the top of the grip")
            if phase in ("CUT_DOWN", "SPLIT", "CUT_UP"):
                grip = self.m.geom("grip").id
                fingers = set()
                for contact in self.d.contact:
                    if grip in contact.geom and contact.dist <= 0:
                        other = contact.geom2 if contact.geom1 == grip else contact.geom1
                        name = self.m.body(self.m.geom_bodyid[other]).name
                        if name.startswith("right_finger"):
                            fingers.add(name.split("_")[1])
                self.min_grasp_fingers = min(self.min_grasp_fingers, len(fingers))
                if not {"finger1", "finger2"}.issubset(fingers) or len(fingers) < 4:
                    raise RuntimeError(f"Insufficient handle contacts: {fingers}")
            yield phase

    def metadata(self):
        return {
            "min_downward_palm_angle_deg": float(np.degrees(np.arcsin(-self.max_palm_z))),
            "min_elbow_outward_mm_left_right": (self.min_elbow_outward * 1000).tolist(),
            "clearance_threshold_mm": 40,
            "mount_twist_deg": MOUNT_TWIST_DEG,
            "palm_rpy_from_reference_deg": list(PALM_RPY_DEG),
            "torso_yaw_deg": YAW,
            "base_m": BASE.tolist(),
            "arm": "Marvin M6S-Lite CCS 750 DexHand L+R",
            "driver_count": self.m.nu,
            "left": "WUJI Hand 2.2 left_with_glove.urdf",
            "right": "WUJI Hand 1 right.xml",
            "guard": "finger_guard_mm.stl",
            "guard_scale_xyz": [1.2, 1.0, 1.2],
            "guard_mount": "left middle finger, fixed",
            "knife": "cleaver.glb",
            "knife_scale": 1.0,
            "grasp": "fixed palm constraint and actuated fingers on box proxy",
            "min_contact_fingers_during_strokes": self.min_grasp_fingers,
            "edge_model": "STL steel convex hull contacts; MCUT plane at the lowest point of the curved edge",
            "food_model": "MCUT rigid geometry with synthetic drag",
        }
