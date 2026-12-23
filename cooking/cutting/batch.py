"""November 16-target test, ported from PhysX to MuJoCo. Ideal fixtures, guide blade."""

import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor

import mujoco as mj
import numpy as np

from ..scene import compile_scene
from .geometry import MCut, Mesh, cutter_quad, ellipsoid, mass_properties
from .stock import add_mesh, split


def batch_scene():
    return ET.fromstring("""
    <mujoco model="MCUT | parallel slices">
      <option timestep=".002" integrator="implicitfast" cone="elliptic"/>
      <visual><global offwidth="1280" offheight="720"/></visual>
      <asset/>
      <worldbody>
        <light pos=".1 -.3 1" dir="0 0 -1"/>
        <geom name="board" type="plane" size=".30 .25 .01" condim="6" solref=".006 1" rgba=".33 .24 .18 1"/>
        <body name="guide" mocap="true" pos="0 0 .11">
          <geom type="box" size=".085 .0005 .03" contype="0" conaffinity="0" rgba=".48 .60 .67 .88"/>
        </body>
      </worldbody>
    </mujoco>""")


def initial(cutter, count):
    part = ellipsoid((0.04, 0.032, 0.024), (0, 0, 0.029), 16, 32)
    for offset, side in ((-0.0025, 1), (0.0025, -1)):
        pieces, _ = cutter.cut(part, cutter_quad([1, 0, 0], offset))
        part = max(pieces, key=lambda p: side * mass_properties(p)["centre"][0])
    return {
        f"stock_0_{i}": Mesh(
            part.vertices + [(i - (count - 1) / 2) * 0.009, 0.0, 0.0], part.triangles, part.materials
        )
        for i in range(count)
    }


class Batch:
    def __init__(self, count):
        if not 1 <= count <= 16:
            raise ValueError("Expected 1 to 16 fixture slots")
        self.cutter = MCut()
        self.count = count
        self.held = initial(self.cutter, count)
        self.free = {}
        self.meshes = dict(self.held)
        self.events = []
        self.peak_extent = 0.0
        self.rebuild()

    def rebuild(self):
        root = batch_scene()
        for name, mesh in (self.free | self.held).items():
            body = ET.SubElement(root.find("worldbody"), "body", name=name)
            if name in self.free:
                ET.SubElement(body, "freejoint", name=name)
            add_mesh(
                root,
                body,
                mesh,
                name,
                mass_properties(mesh)["mass"],
                ".96 .72 .31 1" if name.startswith("stock") else "1 .86 .49 1",
            )
        model = compile_scene(root)
        data = mj.MjData(model)
        if hasattr(self, "d"):
            # Released pieces stay first, so appending bodies preserves their state.
            data.qpos[: self.m.nq] = self.d.qpos
            data.qvel[: self.m.nv] = self.d.qvel
            data.time = self.d.time
        self.m, self.d = model, data
        mj.mj_forward(model, data)

    def cut(self, index, offset):
        patch = cutter_quad([0, 1, 0], offset, -0.001, 0.076, 0.085)

        def worker(mesh):
            return split(self.cutter, mesh, patch, index + 1)

        with ThreadPoolExecutor(max_workers=min(8, self.count)) as pool:
            pairs = list(pool.map(worker, self.held.values()))
        self.held = {f"stock_{index}_{i}": p[0] for i, (p, _) in enumerate(pairs)}
        self.free.update({f"part_{index}_{i}": p[1] for i, (p, _) in enumerate(pairs)})
        self.meshes.update(self.held | self.free)
        self.rebuild()
        self.events.append(
            {
                "time_s": self.d.time,
                "targets": len(pairs),
                "pieces": len(self.free) + len(self.held),
                "volume_error": max(e for _, e in pairs),
            }
        )

    def run(self):
        for i in range(900):
            index = 1 if i < 400 else 2
            y = (-0.010, 0.008)[index - 1]
            t = i % 400
            bottom = np.interp(t, [0, 60, 180, 215, 335], [0.078, 0.078, -0.001, -0.001, 0.078])
            if i in (180, 580):
                self.cut(index, y)
            if i == 740:
                self.free.update(self.held)
                self.held.clear()
                self.rebuild()
            self.d.mocap_pos[0] = [0, y, bottom + 0.03]
            mj.mj_step(self.m, self.d, nstep=5)
            if self.free:
                # A piece can leave the board while all coordinates remain finite.
                centres = self.d.xipos[2 : 2 + len(self.free)]
                self.peak_extent = max(self.peak_extent, np.max(np.abs(centres[:, :2])))
                if self.peak_extent > 0.25 or centres[:, 2].min() < 0:
                    raise RuntimeError("Released fragment left the board")
            if self.d.warning.number.any() or not np.isfinite(self.d.qpos).all():
                raise RuntimeError("Unstable multicut")
            yield "RELEASED" if not self.held else "GUIDED_CUT"
