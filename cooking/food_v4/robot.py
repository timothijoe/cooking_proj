"""Two actuated arms, blade/guard contact and three compliant fingertip contacts."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ..cutting.guided import vertices
from ..cutting.setup750 import (
    CLOSE,
    LEFT_HOME,
    OFFSET,
    RIGHT_HOME,
    TCP,
    axes,
    quat,
    scene750,
)
from ..food_v3.contact import hull_planes
from ..food_v3.hand import Coupled
from ..regrasp import CURL, START
from ..robot import Chain, Robot
from ..scene import TABLE, compile_scene


class Arms(Coupled):
    def build(self, models, *, dual, height):
        root = scene750(0.052)
        w = root.find("worldbody")
        w.remove(w.find("body[@name='potato']"))
        w.remove(w.find("geom[@name='surface']"))
        contact = root.find("contact")
        contact.remove(contact.find("exclude[@body2='potato']"))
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
        guard = w.find(".//body[@name='l_finger_guard']")
        guard.set("quat", quat(axes([96, 0, 0])))
        guard.find("geom").attrib.update(
            priority="1",
            friction=".08 .0001 .00001",
            solref=f"{self.cfg.get('tau', 0.012)} 1",
            solimp=self.cfg.get("imp", ".4 .8 .0005"),
        )
        return compile_scene(root)

    def __init__(self, cfg):
        self.cfg = cfg
        Robot.__init__(self, dual=True)
        m = self.m
        self.pos, self.rot = self.fk(LEFT_HOME)
        self.arm = LEFT_HOME.copy()
        self.q = self.fingers(self.arm, self.d.qpos[self.hand.q], START, np.full(3, CURL))
        for i in self.hand.u[8:12]:
            gain = cfg.get("gain", 1.0)
            m.actuator_gainprm[i, 0] *= gain
            m.actuator_biasprm[i, 1] *= gain
            m.actuator_biasprm[i, 2] *= gain**0.5
        self.n_top = int(np.prod(np.array(cfg["grid"][:2]) + 1))
        self.guard = m.geom("shield").id
        self.blade = m.geom("blade").id
        self.grip = m.geom("grip").id
        self.hand_geoms = [
            g
            for g, b in enumerate(m.geom_bodyid)
            if m.geom_contype[g] and m.body(b).name.startswith("l_") and g != self.guard
        ]
        self.meshes = {g: vertices(m, g) for g in self.hand_geoms + [self.guard, self.blade]}
        self.grasp = Chain(
            m, [f"right_finger{i}_joint{j}" for i in range(1, 6) for j in range(1, 5)]
        )
        self.right = RIGHT_HOME.copy()
        self.y = -0.045
        self.track = False
        self.records = []
        self.tool = []
        self.old = None
        self.push = 0
        self.local = None
        self.hulls = []
        for g in self.hand_geoms:
            if m.geom_bodyid[g] in self.pads:
                local = self.meshes[g]
                self.hulls.append((g, self.pads[m.geom_bodyid[g]], hull_planes(local), local))

    def aim(self, y, z):
        self.right = self.ik(np.array([0.433, y, z]) - OFFSET, TCP, self.right, "right")
        self.command(right=self.right)

    def start(self, shift, tips, curl, z):
        self.place(shift, tips, curl)
        self.reset(self.arm, self.q)
        self.aim(self.y, z)
        self.d.qpos[self.arms["right"].q] = self.right
        self.d.qpos[self.grasp.q] = np.radians(
            [40, 5, 24, 12, 53, 6, 79, 57, 57, -2, 77, 55, 48, -5, 83, 60, 25, -6, 84, 55]
        )
        self.targets[self.grasp.u] = CLOSE
        mj.mj_forward(self.m, self.d)

    def side(self, g, front=True):
        component = self.meshes[g] @ self.d.geom_xmat[g, 3:6]
        return self.d.geom_xpos[g, 1] + (component.min() if front else component.max())

    def target(self, preload):
        return (
            self.side(self.guard)
            - self.side(self.blade, False)
            + self.d.site("edge").xpos[1]
            + preload
        )

    def check_board(self, other):
        if other != self.blade:
            super().check_board(other)

    def before_step(self):
        d, m = self.d, self.m
        self.block.normal = self.block.lateral = 0.0
        self.drag = 0.0
        if self.local is not None:
            mj.mj_fwdPosition(m, d)
            mj.mj_fwdVelocity(m, d)
            edge = d.site("edge").xpos
            speed = np.empty(6)
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_SITE, m.site("edge").id, speed, 0)
            if speed[5] < 0 and edge[2] - TABLE < self.local.top.max():
                self.drag = self.local.advance(edge[2] - TABLE, -speed[5])
                if self.local.crushed:
                    raise RuntimeError("Blade compression limit")
                self.block.normal = self.drag
                # Small residual lateral force on an already engaged blade.
                area = self.local.cut.sum() * self.local.dx
                self.block.lateral = float(
                    self.block.mat.modulus * 0.0003 * area * np.tanh(speed[4] / 0.002)
                )
        super().before_step()
        if len(self.block.prev) < self.n_top:
            self.records[-1] = np.pad(self.records[-1], (0, self.n_top - len(self.block.prev)))
        if self.drag:
            mj.mj_applyFT(
                m,
                d,
                np.array([0.0, -self.block.lateral, self.drag]),
                np.zeros(3),
                d.site("edge").xpos,
                m.body("right_link7").id,
                d.qfrc_applied,
            )

    def forces(self):
        loads = super().forces()
        d, m = self.d, self.m
        guard_n = 0.0
        above = 0.0
        point = np.zeros(3)
        fingers = set()
        edge = d.site("edge").xpos.copy()
        wrench = np.empty(6)
        for i, c in enumerate(d.contact):
            if self.blade in c.geom:
                other = c.geom1 if c.geom2 == self.blade else c.geom2
                if other in self.hand_geoms:
                    raise RuntimeError("Direct blade-hand contact")
                if other == self.guard and c.dist <= 0:
                    mj.mj_contactForce(m, d, i, wrench)
                    if wrench[0] > 0:
                        guard_n += wrench[0]
                        point += c.pos * wrench[0]
            if self.grip in c.geom and c.dist <= 0:
                other = c.geom1 if c.geom2 == self.grip else c.geom2
                name = m.body(m.geom_bodyid[other]).name
                if name.startswith("right_finger"):
                    fingers.add(name.split("_")[1])
        if guard_n:
            point /= guard_n
            above = point[2] - edge[2]
        if guard_n > 3:
            raise RuntimeError(f"Guard force {guard_n:.2f} N")
        blade_y = self.side(self.blade, False)
        gap = self.side(self.guard) - blade_y
        clearance = min(self.side(g) for g in self.hand_geoms) - blade_y
        if clearance < 0.002:
            raise RuntimeError(f"Hand clearance {clearance * 1e3:.2f} mm")
        self.tool.append(
            np.r_[
                guard_n,
                gap,
                edge,
                above,
                point,
                clearance,
                self.drag,
                len(fingers),
                self.block.lateral,
            ]
        )
        return loads
