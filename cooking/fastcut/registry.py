"""Pose-aware piece ownership and conservative finite-blade candidate selection."""

import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from cooking.cutting.geometry import (
    MCut,
    Mesh,
    closed,
    cutter_quad,
    ellipsoid,
    mass_properties,
    plane_frame,
)


@dataclass
class Piece:
    name: str
    mesh: Mesh
    parent: str | None = None
    properties: dict = field(init=False)
    position: np.ndarray = field(init=False)
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    visual: Mesh = field(init=False)

    def __post_init__(self):
        self.properties = mass_properties(self.mesh)
        self.position = self.properties["centre"].copy()
        self.visual = self.mesh
        self.local_lo = self.mesh.vertices.min(axis=0) - self.properties["centre"]
        self.local_hi = self.mesh.vertices.max(axis=0) - self.properties["centre"]

    def world_mesh(self):
        vertices = (self.mesh.vertices - self.properties["centre"]) @ self.rotation.T + self.position
        return Mesh(vertices, self.mesh.triangles, self.mesh.materials)

    def world_bounds(self):
        centre = (self.local_lo + self.local_hi) / 2
        half = (self.local_hi - self.local_lo) / 2
        return self.position + self.rotation @ centre, np.abs(self.rotation) @ half


class Registry:
    def __init__(self, mesh=None, cutter=None):
        self.cutter = cutter or MCut()
        self.counter = 0
        first = Piece("/World/Food0", mesh if mesh is not None else ellipsoid())
        self.pieces = {first.name: first}
        self.initial_volume = first.properties["volume"]
        self.stats = {
            "queries": 0,
            "scanned": 0,
            "candidates": 0,
            "kernel_calls": 0,
            "kernel_s": 0.0,
            "splits": 0,
        }
        self.lineage = []

    def query(self, normal, offset, bottom=-0.01, top=0.15, half_width=0.08, tangent_centre=0.0):
        """Vectorized world AABBs. Only the conservative candidates enter MCUT."""
        frame = plane_frame(normal)
        names = list(self.pieces)
        if not names:
            return []
        centres, half = map(np.array, zip(*(self.pieces[name].world_bounds() for name in names)))
        coordinates = centres @ frame
        radius = half @ np.abs(frame)
        lower = coordinates - radius
        upper = coordinates + radius
        mask = (lower[:, 0] < offset - 1e-9) & (upper[:, 0] > offset + 1e-9)
        mask &= (upper[:, 1] > tangent_centre - half_width) & (lower[:, 1] < tangent_centre + half_width)
        mask &= (upper[:, 2] > bottom) & (lower[:, 2] < top)
        selected = [name for name, keep in zip(names, mask) if keep]
        self.stats["queries"] += 1
        self.stats["scanned"] += len(names)
        self.stats["candidates"] += len(selected)
        return selected

    def prepare_cut(
        self, name, normal, offset, bottom=-0.01, top=0.15, half_width=0.08, tangent_centre=0.0
    ):
        source = self.pieces[name]
        mesh = source.world_mesh()
        frame = plane_frame(normal)
        # Symmetry planes through existing vertices are degenerate for the
        # upstream triangulator. Record a bounded numerical displacement rather
        # than hiding it; this is far below the 1e-7 m geometry tolerance.
        perturbation = 2e-9 if np.min(abs(mesh.vertices @ frame[:, 0] - offset)) < 1e-10 else 0.0
        patch = (
            cutter_quad(normal, offset + perturbation, bottom, top, half_width)
            + frame[:, 1] * tangent_centre
        )
        return mesh, patch, perturbation

    def apply_cut(self, name, fragments, details, cut_id, perturbation, prepared_children=None):
        source = self.pieces[name]
        if len(fragments) == 1:
            if details["intersected"]:
                source.visual = fragments[0]
            return {
                "source": name,
                "complete": False,
                "children": [],
                "changed_visual": details["intersected"],
            }
        if len(fragments) != 2:
            raise RuntimeError(f"Unsupported fragmentation count: {len(fragments)}")
        if prepared_children is None and not all(closed(mesh) for mesh in fragments):
            raise RuntimeError(f"Non-closed cut fragment: {name}, cut {cut_id}")
        children = []
        for i, mesh in enumerate(fragments):
            self.counter += 1
            piece = (
                Piece(f"/World/Food{self.counter}", mesh, parent=name)
                if prepared_children is None
                else prepared_children[i]
            )
            piece.name = f"/World/Food{self.counter}"
            piece.parent = name
            children.append(piece)
        error = abs(sum(p.properties["volume"] for p in children) / source.properties["volume"] - 1)
        if error > 1e-6:
            raise RuntimeError(f"Non-conservative cut: {error}")
        del self.pieces[name]
        self.pieces.update((p.name, p) for p in children)
        self.stats["splits"] += 1
        event = {
            "source": name,
            "complete": True,
            "children": [p.name for p in children],
            "cut": cut_id,
            "volume_error": error,
            "plane_perturbation_m": perturbation,
        }
        self.lineage.append(event)
        return event

    def cut(
        self, name, normal, offset, bottom=-0.01, top=0.15, half_width=0.08, tangent_centre=0.0, cut_id=1
    ):
        mesh, patch, perturbation = self.prepare_cut(
            name, normal, offset, bottom, top, half_width, tangent_centre
        )
        started = time.perf_counter()
        fragments, details = self.cutter.cut(mesh, patch, cut_id=cut_id)
        self.stats["kernel_s"] += time.perf_counter() - started
        self.stats["kernel_calls"] += 1
        return self.apply_cut(name, fragments, details, cut_id, perturbation)

    def cut_many(self, requests, executor, cut_id=1):
        """Independent MCUT contexts run concurrently; registry mutations stay ordered."""
        names = [request["name"] for request in requests]
        if len(set(names)) != len(names):
            raise ValueError("A target may appear only once per batch")
        prepared = [self.prepare_cut(**request) for request in requests]

        def dispatch(item):
            mesh, patch, _ = item
            fragments, details = self.cutter.cut(mesh, patch, cut_id=cut_id)
            children = None
            if len(fragments) == 2:
                if not all(closed(part) for part in fragments):
                    raise RuntimeError("Non-closed parallel cut fragment")
                children = [Piece("pending", part) for part in fragments]
            return fragments, details, children

        started = time.perf_counter()
        results = list(executor.map(dispatch, prepared))
        self.stats["kernel_s"] += time.perf_counter() - started
        self.stats["kernel_calls"] += len(prepared)
        return [
            self.apply_cut(name, result[0], result[1], cut_id, item[2], result[2])
            for name, result, item in zip(names, results, prepared)
        ]

    def cut_plane(self, normal, offset, cut_id=1, **kwargs):
        selected = self.query(normal, offset, **kwargs)
        return [self.cut(name, normal, offset, cut_id=cut_id, **kwargs) for name in selected]

    def validate(self):
        volume = sum(p.properties["volume"] for p in self.pieces.values())
        return {
            "pieces": len(self.pieces),
            "closed": all(closed(p.mesh) for p in self.pieces.values()),
            "volume_error": abs(volume / self.initial_volume - 1),
            "positive_inertia": all(
                np.linalg.eigvalsh(p.properties["inertia"]).min() > 0 for p in self.pieces.values()
            ),
            "triangles": sum(len(p.mesh.triangles) for p in self.pieces.values()),
        }


class IncrementalMeshes:
    """Each immutable birth mesh is written once; active membership is separate."""

    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.saved = set()
        self.writes = 0
        self.bytes = 0

    def save(self, piece):
        if piece.name in self.saved:
            return
        path = self.directory / (piece.name.split("/")[-1] + ".npz")
        np.savez_compressed(
            path,
            vertices=piece.mesh.vertices,
            triangles=piece.mesh.triangles,
            materials=piece.mesh.materials,
        )
        self.saved.add(piece.name)
        self.writes += 1
        self.bytes += path.stat().st_size
