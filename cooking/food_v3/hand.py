"""Standalone left M6Lite 750 / gloved Wuji 2.2 for a tool-free regrasp."""

import mujoco as mj
import numpy as np

from ..cutting.setup750 import LEFT_HOME, scene750
from ..regrasp import CURL, START
from ..robot import Robot
from ..scene import TABLE, compile_scene


class Hand(Robot):
    def build(self, models, *, height, dual):
        root = scene750(0.052)
        w = root.find("worldbody")
        w.remove(w.find("body[@name='Base_R']"))
        middle = w.find(".//body[@name='l_middle_finger_middle']")
        middle.remove(middle.find("body[@name='l_finger_guard']"))
        for parent, select in [
            ("actuator", lambda e: e.get("joint", "").startswith("right")),
            ("contact", lambda e: e.get("body1", "").endswith("_R") or e.get("body1") == "cleaver"),
        ]:
            for e in list(root.find(parent)):
                if select(e):
                    root.find(parent).remove(e)
        # Only a noncolliding placeholder is needed by the common Robot interface.
        w.remove(w.find("body[@name='potato']"))
        w.remove(w.find("geom[@name='surface']"))
        import xml.etree.ElementTree as ET

        ET.SubElement(
            w,
            "geom",
            name="food",
            type="sphere",
            size=".0001",
            pos="0 0 -1",
            rgba="0 0 0 0",
            contype="0",
            conaffinity="0",
        )
        return compile_scene(root)

    def __init__(self):
        super().__init__()
        self.pos, self.rot = self.fk(LEFT_HOME)
        self.arm = LEFT_HOME.copy()
        self.q = self.fingers(self.arm, self.d.qpos[self.hand.q], START, np.full(3, CURL))
        self.reset(self.arm, self.q)
        self.geoms = [
            g for g, b in enumerate(self.m.geom_bodyid) if self.m.geom_contype[g] and b in self.pads
        ]

    def place(self, shift, tips, curl):
        self.arm = self.ik(self.pos + shift, self.rot, self.arm)
        self.q = self.fingers(self.arm, self.q, tips, curl)

    def vertices(self, g):
        m, d = self.m, self.d
        i = m.geom_dataid[g]
        a = m.mesh_vertadr[i]
        return (
            m.mesh_vert[a : a + m.mesh_vertnum[i]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        )


class Coupled(Hand):
    def __init__(self, contact, origin):
        from .contact import hull_planes

        super().__init__()
        self.block = contact
        self.origin = origin
        self.push = 0
        self.hulls = []
        for g in self.geoms:
            v = self.vertices(g)
            local = (v - self.d.geom_xpos[g]) @ self.d.geom_xmat[g].reshape(3, 3)
            self.hulls.append((g, self.pads[self.m.geom_bodyid[g]], hull_planes(local), local))
        self.old = None
        self.records = []

    def before_step(self):
        from .contact import underside

        m, d, b = self.m, self.d, self.block
        dt = m.opt.timestep
        d.qfrc_applied.fill(0.0)
        # mj_step finishes integration without a final position refresh.
        mj.mj_fwdPosition(m, d)
        tips = d.site_xpos[self.tips].copy()
        xy = b.xy @ b.rot.T + self.origin + b.q[:2]
        z = TABLE + b.size[2]
        depths = np.full((3, len(xy)), -np.inf)
        for g, i, planes, local in self.hulls:
            if d.geom_xpos[g, 2] + (local @ d.geom_xmat[g, 6:9]).min() <= z + 0.00002:
                surface = underside(planes, d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], xy)
                depths[i] = np.maximum(depths[i], z - surface)
        self.force, centers = b.solve(depths, dt)
        delta = np.zeros((3, 2)) if self.old is None else tips[:, :2] - self.old
        self.old = tips[:, :2].copy()
        shear = b.planar(self.force, centers, delta, dt, self.push)
        depression = b.C @ b.prev
        self.centers = centers @ b.rot.T + self.origin + b.q[:2]
        for i, load in enumerate(self.force):
            if load > 0:
                point = np.r_[self.centers[i], z - depression.max()]
                mj.mj_applyFT(
                    m,
                    d,
                    np.r_[-shear[i], load],
                    np.zeros(3),
                    point,
                    m.site_bodyid[self.tips[i]],
                    d.qfrc_applied,
                )
        self.records.append(
            np.r_[
                d.time,
                self.force,
                depression.max(),
                b.q,
                b.margin,
                self.push,
                tips.ravel(),
                d.body("l_wrist").xpos,
                b.prev,
            ]
        )

    def forces(self):
        super().forces()
        return self.force.copy()
