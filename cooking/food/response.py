"""Reduced local cutting law, not a continuum solver. All internal quantities are SI."""

import numpy as np

from .catalog import Material

# Fixed tool and loading assumptions for comparing food hypotheses.
EDGE_WIDTH = 0.0008
SIDE_STRAIN = 0.0003
PAD_RADIUS = 0.003
PAD_LOAD = 0.55


def indentation(material: Material, height):
    """Small indentation of an elastic half-space by a circular flat punch."""
    delta = PAD_LOAD / (2 * PAD_RADIUS * material.modulus)
    return {
        "load_n": PAD_LOAD,
        "radius_mm": 1000 * PAD_RADIUS,
        "linear_depth_mm": 1000 * delta,
        "strain": delta / height,
        "exceeds_crush_strain": bool(delta >= height * material.crush_strain),
        "outside_small_indentation": bool(delta >= PAD_RADIUS),
    }


def intervals(mesh, axis, offset, samples=256):
    """Intersect the triangle surface with a plane, then with vertical rays.

    Keep all solid spans along each ray, including gaps between scallion leaves.
    Half-open comparisons avoid double counting shared edges at vertices.
    """
    if axis not in (0, 1) or not np.isfinite(offset) or samples < 2:
        raise ValueError("Expected a vertical section and at least two rays")
    tri = mesh.vertices[mesh.triangles]
    below = tri[:, :, axis] < offset
    cross = tri[below.any(1) & ~below.all(1)]
    if not len(cross):
        raise ValueError("Cut misses the object")
    nxt = np.roll(cross, -1, axis=1)
    mask = (cross[:, :, axis] < offset) != (nxt[:, :, axis] < offset)
    a = cross[mask]
    v = nxt[mask] - a
    p = a + v * ((offset - a[:, axis]) / v[:, axis])[:, None]
    seg = p[:, [1 - axis, 2]].reshape(-1, 2, 2)
    # Sample only within the section footprint, not the whole object bbox.
    xmin, xmax = p[:, 1 - axis].min(), p[:, 1 - axis].max()
    dx = (xmax - xmin) / samples
    a, b = seg[:, 0], seg[:, 1]
    spans = []
    for x in xmin + (np.arange(samples) + 0.5) * dx:
        hit = (a[:, 0] < x) != (b[:, 0] < x)
        left = a[hit]
        vec = b[hit] - left
        z = np.sort(left[:, 1] + (x - left[:, 0]) * vec[:, 1] / vec[:, 0])
        if z.size % 2:
            raise ValueError("Odd number of intersections; inspect the mesh")
        spans.extend((x, lo, hi) for lo, hi in z.reshape(-1, 2) if hi - lo > 1e-9)
    if not spans:
        raise ValueError("Empty material section")
    return np.asarray(spans), float(dx)


class BladeResponse:
    """Independent strips act as compressible springs in series with a fracture slider.

    For height H, imposed depth d, irreversibly cut depth c and line stiffness K,
    the line load is K*(d-c)/(H-c). On fracture it saturates at Gc (N/m).
    """

    def __init__(self, material, mesh, axis, offset, samples=256):
        self.food = material
        self.spans, self.dx = intervals(mesh, axis, offset, samples)
        self.bottom, self.top = self.spans[:, 1:].T
        self.h = self.top - self.bottom
        self.area = float(self.h.sum() * self.dx)
        self.stiffness = material.modulus * EDGE_WIDTH
        self.cut = np.zeros_like(self.h)
        self.crushed = False

    @property
    def cut_fraction(self):
        return float(self.cut.sum() / self.h.sum())

    @property
    def remaining(self):
        return float(np.max(self.h - self.cut))

    def advance(self, edge_z, speed):
        if not np.isfinite([edge_z, speed]).all() or speed < 0:
            raise ValueError("Expected finite blade position and nonnegative feed speed")
        m = self.food
        d = np.clip(self.top - edge_z, 0, self.h)
        remaining = self.h - self.cut
        strain = np.maximum(d - self.cut, 0) / np.maximum(remaining, 1e-12)
        # Solve strain = Gc/K separately for skin and core. Once a layer has
        # ruptured, unloading cannot restore it. A higher threshold than the
        # crush limit means compression damage would happen first.
        skin = m.skin_mm * 0.001
        core_ratio = m.fracture_j_m2 / self.stiffness
        entry_ratio = np.where(self.cut < skin, core_ratio * m.skin_factor, core_ratio)
        if np.any((entry_ratio >= m.crush_strain) & (strain >= m.crush_strain)):
            self.crushed = True
        if not self.crushed and core_ratio < m.crush_strain:
            limit = np.minimum(entry_ratio, m.crush_strain)
            crack = (d - limit * self.h) / (1 - limit)
            past_skin = (self.cut >= skin) | (crack >= skin)
            advance = np.where(past_skin, (d - core_ratio * self.h) / (1 - core_ratio), crack)
            self.cut = np.maximum(self.cut, np.minimum(self.h, advance))
        # Evaluate cutting pressure, viscous loss and sliding drag on both blade faces.
        active = d > self.cut
        elastic = self.stiffness * (d - self.cut).clip(min=0) / np.maximum(self.h - self.cut, 1e-12)
        line = np.minimum(elastic, self.stiffness * m.crush_strain)
        drag = m.damping_ns_m2 * speed * np.count_nonzero(active) * self.dx
        friction = (
            2
            * m.knife_mu
            * m.modulus
            * SIDE_STRAIN
            * np.minimum(d, self.cut).sum()
            * self.dx
            * np.tanh(speed / 0.002)
        )
        return float(line.sum() * self.dx + drag + friction)
