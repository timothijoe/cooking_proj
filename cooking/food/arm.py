"""Separate opt-in 750 experiment on the original potato geometry."""

from ..cutting.setup750 import Slicer750, scene750
from ..scene import compile_scene
from .response import BladeResponse


class Potato750(Slicer750):
    def __init__(self, material, limit_n):
        self.material = material
        self.limit_n = limit_n
        self.local = None
        self.history = []
        super().__init__()

    def build(self, models, *, dual, height):
        self.root = scene750(height)
        self.root.find(".//geom[@name='food']").set("mass", str(self.material.mass_kg))
        # The support plane is specific to stock and its children. Its priority
        # makes the chosen sliding coefficient survive geom mixing and recompiles.
        plane = self.root.find(".//geom[@name='surface']")
        plane.attrib.update(priority="1", friction=f"{self.material.board_mu} .005 .0001")
        return compile_scene(self.root)

    def cutting_drag(self, edge_z, depth, speed):
        if self.local is None:
            self.local = BladeResponse(self.material, self.world(), 1, self.section.offset)
        force = self.local.advance(edge_z, speed)
        self.history.append(
            (self.d.time, len(self.events) + 1, depth, speed, force, self.local.cut_fraction)
        )
        if force > self.limit_n:
            raise RuntimeError("Blade force budget exceeded")
        if self.local.crushed:
            raise RuntimeError("Material compression limit exceeded")
        return force

    def separate(self):
        if self.local is None or self.local.remaining > 0.0007 or self.local.cut_fraction <= 0:
            raise RuntimeError("Uncut material exceeds the 0.7 mm tolerance")
        super().separate()
        self.events[-1].update(
            cut_fraction=self.local.cut_fraction, max_ligament_mm=self.local.remaining * 1000
        )
        self.local = None

    def metadata(self):
        return {
            **super().metadata(),
            "food_model": "V1 reduced strip response + MCUT rigid geometry",
        }
