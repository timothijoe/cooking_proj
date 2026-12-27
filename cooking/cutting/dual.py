"""Dual-arm slicing with a dynamic knife, paired drag and free rigid pieces."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ..regrasp import Regrasp, smooth
from ..robot import Robot
from ..scene import TABLE, assemble, compile_scene
from .geometry import MCut, Mesh, Section, cutter_quad, mass_properties, plane_frame
from .stock import material_scene, split, stock_mesh, transfer

ROTATION = np.eye(3)[:, [1, 2, 0]]
HIGH = TABLE + 0.084
SEED = np.array([-1.23, -1.226, 0.778, -2.168, -1.716, 0.841, 0.857])


def knife_scene(models, height):
    root = assemble(models, dual=True, height=height)
    root.set("model", "Wuji Hand 2 + MARVIN | MCUT")
    prepare_stock(root)
    link = root.find(".//body[@name='right_link7']")
    ET.SubElement(
        link,
        "geom",
        name="grip",
        type="box",
        pos="0 -.008 .095",
        size=".012 .015 .052",
        mass=".075",
        rgba=".12 .15 .18 1",
    )
    ET.SubElement(
        link,
        "geom",
        name="blade",
        type="box",
        pos="0 -.045 .18",
        size=".00035 .05 .094",
        mass=".16",
        rgba=".58 .69 .77 .92",
        solref=".005 1",
    )
    ET.SubElement(link, "site", name="edge", pos="0 -.095 .18", size=".001", rgba="0 0 0 0")
    # The uncut stock admits the blade under paired drag. Slices, hand and board collide normally.
    ET.SubElement(root.find("contact"), "exclude", body1="right_link7", body2="potato")
    return root


class Slicer(Robot):
    stroke_high = HIGH

    def build(self, models, *, dual, height):
        self.root = knife_scene(models, height)
        return compile_scene(self.root)

    def __init__(self, height=0.052):
        super().__init__(dual=True, height=height)
        self.cutter = MCut()
        self.stocks = [stock_mesh(self.m)]
        self.slices = []
        self.events = []
        self.density = self.m.body("potato").mass[0] / mass_properties(self.stocks[0])["volume"]
        self.blade = self.m.geom("blade").id
        self.hand_geoms = [
            g
            for g, b in enumerate(self.m.geom_bodyid)
            if self.m.body(b).name.startswith("l_") and self.m.geom_contype[g]
        ]
        self.min_gap = np.inf
        self.section = None
        self.task = self.make_task()
        self.right = self.arms["right"]
        self.y = -0.064
        self.q = self.solve(self.y, HIGH, SEED)
        self.d.qpos[self.right.q] = self.q
        self.command(right=self.q)
        mj.mj_forward(self.m, self.d)

    def make_task(self):
        return Regrasp(self, segments=3)

    def solve(self, y, z, seed):
        return self.ik([0.253, y, z + 0.095], ROTATION, seed, "right")

    def allowed_stock_contact(self, other):
        return other in (self.board, self.m.geom("surface").id) or self.m.geom(other).name.startswith(
            "slice_"
        )

    def check_board(self, other):
        if other != self.blade and not self.m.geom(other).name.startswith("slice_"):
            super().check_board(other)

    def clearance(self):
        # Conservative separation along world Y, using transformed mesh bounds.
        ids = self.hand_geoms + [self.blade]
        y = self.d.geom_xmat[ids, 3:6]
        bounds = self.m.geom_aabb[ids]
        centres = self.d.geom_xpos[ids, 1] + np.sum(y * bounds[:, :3], axis=1)
        widths = np.sum(np.abs(y) * bounds[:, 3:], axis=1)
        return np.min(centres[:-1] - widths[:-1]) - centres[-1] - widths[-1]

    def forces(self):
        for c in self.d.contact:
            if self.blade in c.geom and any(g in self.hand_geoms for g in c.geom):
                raise RuntimeError("Knife-hand contact")
        return super().forces()

    def before_step(self):
        if self.section is None:
            return
        m, d = self.m, self.d
        d.qfrc_applied.fill(0.0)
        edge = d.site("edge").xpos
        velocity = np.empty(6)
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_SITE, m.site("edge").id, velocity, 0)
        depth = self.section.upper - edge[2]
        speed = -velocity[5]
        if depth > 0 and speed > 0:
            drag = self.cutting_drag(edge[2], depth, speed)
            for name, sign in (("right_link7", 1), ("potato", -1)):
                mj.mj_applyFT(
                    m,
                    d,
                    np.array([0.0, 0.0, sign * drag]),
                    np.zeros(3),
                    edge,
                    m.body(name).id,
                    d.qfrc_applied,
                )
            self.peak = max(self.peak, drag)

    def cutting_drag(self, edge_z, depth, speed):
        """Legacy force law. Subclasses can supply a local blade response in N."""
        capacity = (
            5 * np.exp(-depth / 0.003)
            + 100 * self.section.edge_length(edge_z)
            + 25 * depth
            + 10 * speed
        )
        return 0.07 * capacity * np.tanh(speed / 0.002) * min(depth / 0.0006, 1.0)

    def world(self):
        stock = self.stocks[-1]
        b = self.d.body("potato")
        return Mesh(stock.vertices @ b.xmat.reshape(3, 3).T + b.xpos, stock.triangles, stock.materials)

    def separate(self):
        edge = self.d.site("edge").xpos.copy()
        frame = plane_frame([0, 1, 0])
        mesh = self.world()
        section = Section(mesh.vertices, mesh.triangles, frame, edge[1])
        if edge[2] > section.lower + 0.0007 or self.peak <= 0:
            raise RuntimeError(f"Blade did not cut through: {edge[2] - section.lower:.6f}")
        quad = cutter_quad([0, 1, 0], edge[1], section.lower - 0.001, HIGH, 0.094) + [edge[0], 0, 0]
        parts, error = split(self.cutter, mesh, quad, len(self.slices) + 1)
        b = self.d.body("potato")
        stock, piece = [
            Mesh((p.vertices - b.xpos) @ b.xmat.reshape(3, 3), p.triangles, p.materials) for p in parts
        ]
        scene = material_scene(self.root, stock, self.slices + [piece], self.density)
        m, d = transfer(scene, self.m, self.d)
        self.m, self.d, self.scratch = m, d, mj.MjData(m)
        self.stocks.append(stock)
        self.slices.append(piece)
        self.events.append(
            {
                "time_s": d.time,
                "pieces": len(self.stocks),
                "edge": edge.tolist(),
                "bottom_m": section.lower,
                "volume_error": error,
                "peak_drag_n": self.peak,
            }
        )

    def finish_descent(self):
        """Optionally refine the last millimetre under measured feedback."""
        return ()

    def heights(self, descending):
        bottom = TABLE + 0.00015
        if descending:
            for i in range(1, 106):
                yield self.stroke_high + (bottom - self.stroke_high) * smooth(min(1, i / 95))
        else:
            for i in range(1, 76):
                yield bottom + (self.stroke_high - TABLE - 0.00015) * smooth(i / 75)

    def stroke(self):
        self.peak = 0.0
        mesh = self.world()
        self.section = Section(mesh.vertices, mesh.triangles, plane_frame([0, 1, 0]), self.y)
        try:
            for z in self.heights(descending=True):
                self.advance(self.y, z)
                yield "CUT_DOWN"
            yield from self.finish_descent()
        finally:
            self.section = None
            self.d.qfrc_applied.fill(0.0)
        self.separate()
        yield "SPLIT"
        for z in self.heights(descending=False):
            self.advance(self.y, z)
            yield "CUT_UP"

    def advance(self, y, z):
        self.q = self.solve(y, z, self.q)
        self.command(right=self.q)
        self.task.regulate()
        self.task.tick()
        if self.task.loads.min() < 0.08:
            raise RuntimeError(f"Support lost: {self.task.loads}")

    def run(self, cycles=3):
        yield from self.task.approach()
        for _ in range(cycles):
            step = 0
            for phase in self.task.move():
                yield phase
                if phase != "SUPPORT_RETREAT":
                    continue
                step += 1
                if step % 80 == 0:
                    target = -0.064 + 0.005 * len(self.slices)
                    for i in range(1, 26):
                        self.advance(self.y + (target - self.y) * smooth(i / 25), HIGH)
                        yield "FOLLOW"
                    self.y = target
                    yield from self.stroke()


def prepare_stock(root):
    root.find("option").set("impratio", "10")
    board = root.find(".//geom[@name='board']")
    # Flat plane contacts for food only. The robot still sees the finite board.
    board.attrib.update(contype="0", conaffinity="1")
    ET.SubElement(
        root.find("worldbody"),
        "geom",
        name="surface",
        type="plane",
        pos=f".44 0 {TABLE}",
        size=".215 .25 .01",
        condim="6",
        solref=".01 1",
        contype="4",
        conaffinity="0",
        rgba="0 0 0 0",
    )
    root.find(".//geom[@name='food']").attrib.update(contype="2", conaffinity="7")
    root.find(".//geom[@name='food']").set("solref", ".01 1")
    root.find(".//body[@name='potato']/freejoint").set("name", "stock")
