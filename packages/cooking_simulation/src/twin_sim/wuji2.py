"""Wuji Hand 2 official-model adapter. Simulation only; radians and SI units.

The ordering is finger-major, using Hand 2 anatomical names. A 20-element
Hand 1 recording/policy is NOT a compatible trajectory merely by its shape.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_core.paths import asset_root


FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")
ASSET_COMMIT = "c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95"


def model_path(side="left", revision="beta2", *, with_mount=False, format="mjcf") -> Path:
    if side not in ("left", "right") or revision not in ("beta1", "beta2"):
        raise ValueError("expected left/right and beta1/beta2")
    if format not in ("mjcf", "urdf"):
        raise ValueError("format must be mjcf or urdf")
    suffix = "_with_mount" if with_mount else ""
    extension = "xml" if format == "mjcf" else "urdf"
    path = (asset_root() / "wuji-description" / "hand2" / f"hand2_{revision}"
            / "body" / format / f"{side}{suffix}.{extension}")
    if not path.is_file():
        raise FileNotFoundError(f"Missing Wuji Hand 2 model: {path}; see tutorials/wuji2_simulation.md")
    return path


def joint_names(side="left"):
    if side not in ("left", "right"):
        raise ValueError("side must be left or right")
    prefix = "l" if side == "left" else "r"
    return tuple(f"{prefix}_{finger}_{joint}"
                 for finger in FINGERS
                 for joint in (("cmc_flex", "cmc_abd", "mcp", "ip") if finger == "thumb"
                               else ("mcp_flex", "mcp_abd", "pip", "dip")))


def scene_xml(side="left", revision="beta2", *, with_mount=False) -> str:
    """Keep official physics and collision masks; add only a preview light."""
    path = model_path(side, revision, with_mount=with_mount)
    root = ET.parse(path).getroot()
    compiler = root.find("compiler")
    meshdir = (path.parent / compiler.get("meshdir", "")).resolve()
    compiler.attrib.pop("meshdir", None)
    for mesh in root.findall("./asset/mesh"):
        mesh.set("file", str(meshdir / mesh.get("file")))
    ET.SubElement(root.find("worldbody"), "light", pos="0 -0.5 0.5", dir="0 1 -1")
    return ET.tostring(root, encoding="unicode")


class Wuji2Simulation:
    """Explicit joint/site mapping independent of compiled actuator ordering."""

    def __init__(self, side="left", revision="beta2", *, with_mount=False):
        self.side, self.revision = side, revision
        self.with_mount = with_mount
        self.model = m = mujoco.MjModel.from_xml_string(
            scene_xml(side, revision, with_mount=with_mount))
        self.data = mujoco.MjData(m)
        self.names = joint_names(side)
        self.joint_ids = np.array([m.joint(name).id for name in self.names])
        self.qpos_ids = m.jnt_qposadr[self.joint_ids].copy()
        self.dof_ids = m.jnt_dofadr[self.joint_ids].copy()
        actuators = []
        for joint in self.joint_ids:
            ids = np.flatnonzero((m.actuator_trntype == mujoco.mjtTrn.mjTRN_JOINT)
                                 & (m.actuator_trnid[:, 0] == joint))
            if len(ids) != 1:
                raise ValueError("Hand 2 requires exactly one actuator per joint")
            actuators.append(ids[0])
        self.actuator_ids = np.array(actuators)
        if m.nu != 20 or not np.all(m.actuator_forcelimited[self.actuator_ids]):
            raise ValueError("Hand 2 requires 20 finite-force actuators")
        ranges = m.jnt_range[self.joint_ids]
        controls = m.actuator_ctrlrange[self.actuator_ids]
        self.limits = np.column_stack((np.maximum(ranges[:, 0], controls[:, 0]),
                                      np.minimum(ranges[:, 1], controls[:, 1])))
        prefix = "l" if side == "left" else "r"
        self.tip_ids = np.array([m.site(f"{prefix}_{finger}_tip").id for finger in FINGERS])
        self.pad_geom_ids = []
        if revision == "beta2":
            for finger in FINGERS:
                body = m.body(f"{prefix}_{finger}_tip_sensor_frame").id
                ids = np.flatnonzero((m.geom_bodyid == body)
                                     & ((m.geom_contype != 0) | (m.geom_conaffinity != 0)))
                if len(ids) != 1:
                    raise ValueError("expected one collision mesh per fingertip sensor pad")
                self.pad_geom_ids.append(int(ids[0]))
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.command(np.clip(np.zeros(20), self.limits[:, 0], self.limits[:, 1]))
        mujoco.mj_forward(self.model, self.data)

    def command(self, target):
        values = np.asarray(target, dtype=float)
        if values.shape != (20,) or not np.isfinite(values).all():
            raise ValueError("Hand 2 target must have shape (20,) with finite radians")
        if np.any(values < self.limits[:, 0]) or np.any(values > self.limits[:, 1]):
            raise ValueError("Hand 2 target exceeds official joint/actuator limits")
        self.data.ctrl[self.actuator_ids] = values

    def step(self, duration_s=.02):
        dt = float(self.model.opt.timestep)
        if not np.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("duration must be positive and finite")
        steps = round(duration_s / dt)
        if steps < 1 or not np.isclose(steps * dt, duration_s, rtol=0, atol=1e-10):
            raise ValueError("duration must be a multiple of the physical timestep")
        for _ in range(steps):
            mujoco.mj_step(self.model, self.data)
            if (not np.isfinite(self.data.qpos).all()
                    or not np.isfinite(self.data.qvel).all()
                    or np.any(self.data.warning.number)):
                raise RuntimeError("Hand 2 dynamics produced non-finite state or MuJoCo warning")

    def fingertip_loads_n(self):
        """Ideal summed normal contact load, NOT calibrated taxel pressure data."""
        if self.revision != "beta2":
            raise NotImplementedError("Beta 1 has no attached fingertip sensor pad")
        loads = np.zeros(5)
        lookup = {geom: i for i, geom in enumerate(self.pad_geom_ids)}
        force = np.zeros(6)
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            mujoco.mj_contactForce(self.model, self.data, i, force)
            for geom in (contact.geom1, contact.geom2):
                if geom in lookup:
                    loads[lookup[geom]] += max(0., force[0])
        return loads

    def observation(self):
        return {
            "joint_names": self.names,
            "position_rad": self.data.qpos[self.qpos_ids].copy(),
            "velocity_rad_s": self.data.qvel[self.dof_ids].copy(),
            "target_rad": self.data.ctrl[self.actuator_ids].copy(),
            "actuator_force_nm": self.data.actuator_force[self.actuator_ids].copy(),
            "fingertip_position_m": self.data.site_xpos[self.tip_ids].copy(),
            "fingertip_normal_load_n": self.fingertip_loads_n() if self.revision == "beta2" else None,
        }


def demo_target(time_s):
    """Gentle two-second close/open cycle; a joint demonstration, not a grasp."""
    amplitude = .5 - .5 * np.cos(np.pi * time_s)
    target = np.zeros((5, 4))
    target[1:, (0, 2, 3)] = np.array([.30, .45, .30]) * amplitude
    target[0, (0, 2, 3)] = np.array([.12, .20, .20]) * amplitude
    return target.ravel()
