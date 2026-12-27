from dataclasses import replace

import numpy as np

from ..assets import PROJECT
from ..cutting.geometry import MCut, Mesh, cutter_quad
from ..cutting.stock import split
from ..food.catalog import load_catalog, load_mesh
from ..food.response import BladeResponse
from ..regrasp import CURL, smooth
from ..scene import TABLE
from .robot import Arms
from .stock import Stock

CONFIG = PROJECT / "manifests/food_physics_v4.json"


def tofu(cfg):
    mesh = load_mesh("tofu_block")
    v = mesh.vertices[:, [1, 0, 2]] * [-1.0, 1.0, 1.0]
    scale = cfg["length_mm"] * 0.001 / np.ptp(v[:, 1])
    v[:, 1] *= scale
    food = replace(load_catalog()["tofu_block"], mass_kg=float(0.027 * scale))
    return Mesh(v, mesh.triangles, mesh.materials), food


class Run:
    def __init__(self, cfg, verbose=False):
        self.cfg = cfg
        self.mesh, self.mat = tofu(cfg)
        self.size = np.ptp(self.mesh.vertices, axis=0)
        r = self.r = Arms(cfg)
        r.block = Stock(self.size, self.mat, cfg)
        r.origin = np.array(cfg["origin_m"])
        self.blocks = [r.block]
        self.stocks = [self.mesh]
        self.origins = [r.origin.copy()]
        self.z = TABLE + self.size[2]
        self.hover = TABLE + cfg["hover_mm"] * 0.001
        self.tips = np.column_stack(
            [np.array([0.433, 0]) + np.array(cfg["anchors_mm"]) * 0.001, np.full(3, self.z + 0.005)]
        )
        self.anchors = self.tips[:, :2].copy()
        self.curl = np.full(3, CURL)
        self.shift = np.array([-0.001, 0, self.z + 0.005 - 0.315])
        self.loads = np.zeros(3)
        self.force_target = cfg["target_n"]
        self.frames = []
        self.phases = []
        self.events = []
        self.pieces = []
        self.verbose = verbose
        self.preload = cfg["preload_mm"] * 0.001
        self.cutter = MCut()
        r.start(self.shift, self.tips, self.curl, self.hover)
        self.follow = False
        self.prev_y = None

    def tick(self, phase, z=None, reg=(0, 1, 2)):
        r = self.r
        for j in reg:
            self.tips[j, 2] += np.clip(
                (self.loads[j] - self.force_target) * 0.00075, -0.00006, 0.00008
            )
            self.tips[j, :2] += np.clip(
                0.17 * (self.anchors[j] - r.d.site_xpos[r.tips[j], :2]), -0.00008, 0.00008
            )
        r.place(self.shift, self.tips, self.curl)
        r.command(left=r.arm, hand=r.q)
        if self.follow:
            desired = r.target(self.preload)
            if self.prev_y is None:
                self.prev_y = desired
            ff = (desired - self.prev_y) * self.cfg.get("lead", 0)
            self.prev_y = desired
            r.y += np.clip(desired + ff - r.y, -0.0001, 0.0001)
        r.aim(r.y, self.hover if z is None else z)
        self.loads = r.step()
        self.frames.append(r.d.qpos.copy())
        self.phases.append(phase)
        if self.verbose and len(self.frames) % 20 == 0:
            t = np.asarray(r.tool[-100:])
            print(
                len(self.frames),
                phase,
                "f",
                self.loads.round(4),
                "guard",
                np.round([t[:, 0].min(), t[:, 0].max(), np.mean(t[:, 0] > 0)], 4),
                "gap",
                round(t[-1, 1] * 1e3, 3),
                "edge",
                t[-1, 2:5].round(5),
                "slip",
                np.round(r.block.q * 1000, 3),
                flush=True,
            )

    def press(self):
        r = self.r
        for k in range(100):
            dz = 0.005 * (1 - smooth((k + 1) / 100))
            self.shift[2] = self.z + dz - 0.315
            self.tips[:, 2] = self.z + dz
            self.tick("approach", reg=())
        for _ in range(210):
            self.tick("press")
        start = r.y
        for k in range(90):
            r.y = start + (r.target(self.preload) - start) * smooth((k + 1) / 90)
            self.tick("align")
        self.follow = True
        for _ in range(45):
            self.tick("settle")

    def feed(self, j):
        steps = self.cfg.get("feed_steps", 130)
        for i in range(steps):
            s = (j + smooth((i + 1) / steps)) / 3
            self.shift[1:] = [s * self.cfg["retreat_mm"] * 0.001, self.z - 0.315 + 0.004 * s]
            self.curl[1] = CURL + (0.09 - CURL) * s
            for k in [0, 2]:
                self.curl[k] = CURL + (0.09 - CURL) * s
            self.tick("feed" + str(j + 1))
        for _ in range(35):
            self.tick("ready")

    def transfer(self, j):
        start = self.tips[j].copy()
        dy = self.cfg["step_mm"] * 0.001
        for i in range(85):
            u = (i + 1) / 85
            self.tips[j] = start + [
                0,
                dy * smooth(np.clip((u - 0.25) / 0.50, 0, 1)),
                0.004 * np.sin(u * np.pi) ** 2
                + self.cfg.get("landing_mm", 0.36) * 0.001 * smooth(u),
            ]
            self.tick("index" if j == 0 else "ring", reg=[k for k in range(3) if k != j])
        self.anchors[j, 1] += dy
        for i in range(self.cfg.get("settle_steps", 90)):
            if j == 2:
                u = smooth(min(1, (i + 1) / 60))
                self.force_target = (
                    self.cfg["target_n"] * (1 - u)
                    + self.cfg.get("last_n", self.cfg["target_n"]) * u
                )
            self.tick("reseat")

    def cut(self):
        r = self.r
        offset = r.d.site("edge").xpos[1] - self.origins[0][1] - r.block.q[1]
        r.local = BladeResponse(self.mat, self.mesh, 1, offset)
        start = len(r.tool)
        steps = self.cfg.get("down_steps", 105)
        for k in range(steps + 15):
            self.tick(
                "down",
                self.hover + (TABLE + 0.00008 - self.hover) * smooth(min(1, (k + 1) / steps)),
            )
        edge = r.d.site("edge").xpos.copy()
        plane = edge[1] - self.origins[0][1] - r.block.q[1]
        if (
            r.local.remaining > 0.00035
            or edge[2] > TABLE + 0.00035
            or edge[2] < TABLE - 0.00035
            or r.local.cut_fraction < 0.99
        ):
            raise RuntimeError("Blade did not reach the separation tolerance")
        parts, error = split(
            self.cutter, self.mesh, cutter_quad([0, 1, 0], plane), len(self.events) + 1
        )
        thickness = (plane - self.mesh.vertices[:, 1].min()) * 1000
        r.block, advance = r.block.remesh(self.mesh, parts[0])
        r.origin = r.origin + advance
        self.blocks.append(r.block)
        self.origins.append(r.origin.copy())
        self.mesh = parts[0]
        self.pieces.append(parts[1])
        self.stocks.append(self.mesh)
        t = np.array(r.tool[start:])
        evt = {
            "time": r.d.time,
            "tick": len(self.frames),
            "thickness_mm": float(thickness),
            "offset_mm": float(plane * 1000),
            "remaining_mm": 1000 * r.local.remaining,
            "fraction": r.local.cut_fraction,
            "volume_error": error,
            "force_n": float(t[:, 10].max()),
            "wander_mm": float(np.ptp(t[t[:, 4] < self.z, 3]) * 1000),
        }
        self.events.append(evt)
        if self.verbose:
            print(evt, flush=True)
        r.local = None
        steps = self.cfg.get("up_steps", 120)
        for k in range(steps + 12):
            self.tick(
                "up",
                TABLE + 0.00008 + (self.hover - TABLE - 0.00008) * smooth(min(1, (k + 1) / steps)),
            )

    def run(self):
        self.press()
        for j in range(3):
            self.feed(j)
            self.cut()
            if j < 2:
                self.transfer(2 * j)
        for _ in range(30):
            self.tick("hold")
