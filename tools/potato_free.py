"""Offline free potato comparison. Regenerate mass, hull and inertia after every cut."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from . import potato_cut as pc
from cooking.cutting.geometry import MCut, Mesh, closed, cutter_quad, mass_properties


def rotation(quat):
    return Rotation.from_quat(np.roll(quat, -1, axis=-1)).as_matrix()


def local_plane(pose, y):
    """World y = y intersects the original material frame at n.x = offset."""
    normal = rotation(pose[3:])[1]
    return normal, y - pose[1]


def section(food, normal, offset, num):
    # Use millimetres for MCUT's floating-polygon partitioner.
    mm = Mesh(food.vertices * 1000, food.triangles, food.materials)
    parts, info = MCut().cut(mm, 1000 * cutter_quad(normal, offset), num)
    if not info["intersected"] or len(parts) != 2 or not all(closed(p) for p in parts):
        raise ValueError("Incomplete cut")
    for p in parts:
        p.vertices /= 1000
    return sorted(parts, key=lambda p: (p.vertices @ normal).max())


class FreeStock:
    def __init__(self, food, friction=0.5, shear=0.12, yaw=0.0, xy=(0.0, 0.0)):
        self.remainder = food
        self.volume = mass_properties(food)["volume"]
        self.density = 0.19 / self.volume
        self.friction, self.shear, self.yaw = friction, shear, yaw
        self.xy = np.asarray(xy, dtype=float)
        self.regulator = None
        self.retimed = False
        self.audit = False
        self.weak = []
        self.pieces = []
        self.events = []
        self.planes = []
        self.history = []
        self.cut_time = -1.0
        self.force = np.zeros(3)

    def prepare(self, xml):
        self.xml = deepcopy(xml)
        world = self.xml.find("worldbody")
        asset = self.xml.find("asset")
        asset.remove(asset.find("mesh[@name='potato']"))
        world.remove(world.find("geom[@name='stock']"))
        world.find("geom[@name='board']").attrib.update(
            priority="2", condim="6", friction=f"{self.friction} .001 .0003", solref=".004 1"
        )
        # Only the released slices see the slice-side wedge. The remaining food
        # feels a smooth cutting load instead of a solid steel hull inside it.
        blade = ET.SubElement(world, "body", mocap="true", name="slice_side")
        ET.SubElement(
            blade,
            "geom",
            type="box",
            size=".09 .001425 .042",
            name="wedge",
            contype="16",
            conaffinity="0",
            friction=".09 .001 .0001",
            solref=".006 1",
        )

    def compile(self):
        xml = deepcopy(self.xml)
        world = xml.find("worldbody")
        for i, p in enumerate([self.remainder, *self.pieces]):
            name = f"slice{i}" if i else "stock"
            v = p.vertices
            pc.mesh(xml.find("asset"), name, v[ConvexHull(v).vertices])
            prop = mass_properties(p, self.density)
            body = ET.SubElement(world, "body", name=name)
            ET.SubElement(body, "freejoint")
            ET.SubElement(
                body,
                "inertial",
                mass=str(prop["mass"]),
                pos=pc.vec(prop["centre"]),
                fullinertia=pc.vec(prop["inertia"][[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]),
            )
            ET.SubElement(
                body,
                "geom",
                name=name,
                type="mesh",
                mesh=name,
                priority="1",
                condim="4",
                contype="8",
                conaffinity="27" if i else "11",
                friction=".18 .001 .0001" if i else ".65 .001 .0001",
                solref=".009 1",
            )
        m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
        m.opt.timestep = pc.STEP / pc.N
        m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        m.opt.cone = mj.mjtCone.mjCONE_ELLIPTIC
        m.opt.impratio = 5
        self.stock = m.body("stock").id
        self.allowed = {
            m.geom(n).id
            for n in ("stock", "board", "wedge", *[f"slice{j+1}" for j in range(len(self.pieces))])
        }
        return m, mj.MjData(m)

    def food_contact(self, a, h):
        return a in self.allowed and h in self.allowed

    def start(self):
        m, d = self.compile()
        d.qpos[22:24] = self.xy / 1000
        d.qpos[24] = 0.0003
        d.qpos[25:29] = np.roll(Rotation.from_euler("z", self.yaw, degrees=True).as_quat(), 1)
        return m, d

    def load(self, d, phase, y, z):
        ramp = pc._stroke((d.time - self.cut_time) / 0.04)
        d.mocap_pos[1] = [0, y + 0.001425 - 0.00285 * ramp, z + 0.042]
        d.xfrc_applied[self.stock] = 0
        self.force[:] = 0
        if phase == "down" and z < 0.058:
            # Prescribed depth envelope, uncalibrated. No fracture model.
            gain = np.sin(np.pi * z / 0.058)
            self.force[:] = [0, self.shear * gain, -gain]
            d.xfrc_applied[self.stock, :3] = self.force
            point = np.array([0, y, z])
            d.xfrc_applied[self.stock, 3:] = np.cross(point - d.xipos[self.stock], self.force)

    def record(self, m, d, tick, phase, u, ky):
        pose = d.qpos[22:29].copy()
        if phase == "down" and u == 1:
            print("Cut", tick, pose[:3] * 1e3, flush=True)
            normal, offset = local_plane(pose, ky * 0.001)
            part, self.remainder = section(self.remainder, normal, offset, len(self.pieces) + 1)
            self.pieces.append(part)
            self.planes.append((offset - normal[2] * 0.027) / normal[1] * 1000)
            self.events.append(tick)
            self.cut_time = d.time
            new, state = self.compile()
            assert new.geom("stock").id == m.geom("stock").id
            # Both children keep the parent's material origin and rigid velocity.
            state.qpos[: m.nq] = d.qpos
            state.qvel[: m.nv] = d.qvel
            state.qpos[-7:] = pose
            state.qvel[-6:] = d.qvel[22:28]
            state.ctrl[:] = d.ctrl
            state.mocap_pos[:] = d.mocap_pos
            state.time = d.time
            m, d = new, state
            mj.mj_forward(m, d)
        poses = np.tile(pose, (pc.COUNT + 1, 1))
        poses[: len(self.pieces)] = d.qpos[29:].reshape(-1, 7)
        self.history.append(poses)
        return m, d

    def save(self, a, out, group):
        poses = np.array(self.history)
        pieces = self.pieces + [self.remainder]
        error = abs(sum(mass_properties(p)["volume"] for p in pieces) / self.volume - 1)
        if len(self.events) != pc.COUNT or np.any(np.diff(self.planes) <= 0):
            raise ValueError("Invalid cut order")
        if error > 1e-6:
            raise ValueError("Volume mismatch")
        if self.regulator is not None:
            a["regulator"] = np.array(self.regulator.history)
        np.savez_compressed(out / "trace.npz", **a)
        np.savez_compressed(
            out / "slices.npz",
            poses=poses,
            events=self.events,
            **{
                f"{key}{i}": getattr(p, key)
                for i, p in enumerate(pieces)
                for key in ("vertices", "triangles", "materials")
            },
        )
        t = poses[:, -1]
        start = 99
        rot = rotation(t[:, 3:]) @ rotation(t[start, 3:]).T
        # Track the same material point, not the changing centre of mass.
        drift = (t[:, :2] - t[start, :2]) * 1000
        yaw = np.degrees(np.arctan2(rot[:, 1, 0], rot[:, 0, 0]))
        tilt = np.degrees(np.arccos(np.clip(rot[:, 2, 2], -1, 1)))
        np.savez_compressed(out / "motion.npz", xy=drift, yaw=yaw, tilt=tilt)
        report = dict(
            force_feedback=self.regulator is not None,
            retimed=self.retimed or self.regulator is not None,
            audit=self.audit,
            passed_support_checks=not self.weak,
            timestep_ms=1000 * pc.STEP / pc.N,
            weak_frames=len(set(self.weak)),
            free=True,
            fast_pair=True,
            guide="middle",
            groups=pc.FAST_GROUPS[group],
            overlap_ms=[120] * 4,
            target_pitch_mm=5.0,
            friction=self.friction,
            shear=self.shear,
            start_yaw=self.yaw,
            start_xy_mm=self.xy.tolist(),
            volume_relative_error=error,
            cuts=len(self.events),
            pitch_mm=np.diff(self.planes).tolist(),
            peak_shift_mm=float(np.linalg.norm(drift[start:], axis=1).max()),
            peak_yaw_deg=float(abs(yaw[start:]).max()),
            peak_tilt_deg=float(tilt[start:].max()),
        )
        (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(report, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("group", choices=pc.FAST_GROUPS)
    parser.add_argument("--friction", type=float, default=0.5)
    parser.add_argument("--shear", type=float, default=0.12)
    parser.add_argument("--xy", type=float, nargs=2, default=(0.0, 0.0), metavar=("X_MM", "Y_MM"))
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument(
        "--audit",
        action="store_true",
        help="Offline diagnostic only. Continue through low support and record the affected frames.",
    )
    parser.add_argument("--fine", action="store_true")
    parser.add_argument("--force", action="store_true")
    parser.add_argument(
        "--retimed",
        action="store_true",
        help="Use the longer finger lift/landing schedule alone as a control",
    )
    args = parser.parse_args()
    if (args.force or args.retimed) and args.group != "index":
        parser.error("Force experiments use index-first B")
    if args.fine:
        pc.N = 20
    args.out.mkdir(parents=True, exist_ok=False)
    food = pc.stock()
    dyn = FreeStock(food, args.friction, args.shear, args.yaw, args.xy)
    if args.force:
        from .potato_force import PadForce

        dyn.regulator = PadForce()
    dyn.audit = args.audit
    dyn.retimed = args.retimed
    model = pc.build(food, fast=True, dynamics=dyn)
    try:
        a = pc.simulate(*model, fast=True, first_group=args.group, overlap_ms=120, dynamics=dyn)
    except (ValueError, RuntimeError) as exc:
        (args.out / "stop.json").write_text(
            json.dumps(
                dict(cuts=len(dyn.events), error=str(exc), time_s=len(dyn.history) * pc.STEP), indent=2
            )
            + "\n"
        )
        raise
    dyn.save(a, args.out, args.group)


if __name__ == "__main__":
    main()
