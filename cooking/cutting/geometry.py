"""MCUT geometry bridge, independent of both Isaac Sim and MuJoCo.

The constants below are the C API values in pinned upstream MCUT v1.3.0,
047d75ffe6e33ede572cb25217047a4756188401. The official library is dynamically
loaded without modifying its source. See vendor/essential/core/mcut/LICENSE.txt.
"""

from __future__ import annotations

import ctypes as C
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..assets import VENDOR


@dataclass
class Mesh:
    vertices: np.ndarray
    triangles: np.ndarray
    materials: np.ndarray


def ellipsoid(radii=(0.060, 0.032, 0.026), centre=(0.0, 0.0, 0.026), rings=24, segments=48):
    vertices = [[0.0, 0.0, -1.0]]
    for i in range(1, rings):
        theta = np.pi * i / rings
        for j in range(segments):
            phi = 2 * np.pi * j / segments
            vertices.append([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), -np.cos(theta)])
    vertices.append([0.0, 0.0, 1.0])
    top = len(vertices) - 1
    faces = []
    for j in range(segments):
        k = (j + 1) % segments
        faces.append([0, 1 + k, 1 + j])
        for i in range(rings - 2):
            a, b = 1 + i * segments + j, 1 + i * segments + k
            c, d = a + segments, b + segments
            faces.extend(([a, b, d], [a, d, c]))
        faces.append([top, 1 + (rings - 2) * segments + j, 1 + (rings - 2) * segments + k])
    vertices = np.asarray(vertices) * radii + centre
    faces = np.asarray(faces, dtype=np.uint32)
    return Mesh(vertices, faces, np.zeros(len(faces), dtype=np.int32))


def mass_properties(mesh, density=1000.0):
    a, b, c = mesh.vertices[mesh.triangles].transpose(1, 0, 2)
    volumes = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6
    volume = volumes.sum()
    if volume <= 0:
        raise ValueError("Mesh must have positive oriented volume")
    sums = a + b + c
    centre = (volumes[:, None] * sums).sum(axis=0) / (4 * volume)
    second = np.einsum("n,ni,nj->ij", volumes, sums, sums)
    for points in (a, b, c):
        second += np.einsum("n,ni,nj->ij", volumes, points, points)
    central = second / 20 - volume * np.outer(centre, centre)
    inertia = density * (np.trace(central) * np.eye(3) - central)
    return {
        "volume": float(volume),
        "mass": float(density * volume),
        "centre": centre,
        "inertia": inertia,
    }


def closed(mesh):
    f = mesh.triangles
    edges = np.concatenate((f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]))
    _, count = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
    return bool(len(count) and np.all(count == 2))


def plane_frame(normal):
    normal = np.asarray(normal, dtype=float)
    length = np.linalg.norm(normal)
    if not np.isfinite(length) or length < 1e-12:
        raise ValueError("Invalid cutting normal")
    normal = normal / length
    # Trigonometric normals such as cos(pi/2) contain roundoff components.
    # Canonicalize only machine-scale components before MCUT's predicates.
    normal[np.abs(normal) < 1e-14] = 0.0
    normal /= np.linalg.norm(normal)
    up = np.array([0.0, 0.0, 1.0]) - normal * normal[2]
    if np.linalg.norm(up) < 1e-8:
        up = np.array([1.0, 0.0, 0.0]) - normal * normal[0]
    up /= np.linalg.norm(up)
    tangent = np.cross(up, normal)
    return np.column_stack((normal, tangent, up))


def cutter_quad(normal, offset, bottom=-0.02, top=0.15, half_width=0.12):
    frame = plane_frame(normal)
    normal, tangent, up = frame[:, 0], frame[:, 1], frame[:, 2]
    centre = normal * offset
    # Winding is +normal; this is a finite blade-swept patch, not a half-space.
    return np.array(
        [
            centre - tangent * half_width + up * bottom,
            centre + tangent * half_width + up * bottom,
            centre + tangent * half_width + up * top,
            centre - tangent * half_width + up * top,
        ]
    )


class MCut:
    def __init__(self, library=None):
        path = library or os.environ.get("COOKING_MCUT_LIBRARY") or VENDOR / "mcut/build/bin/libmcut.so"
        self.path = Path(path).resolve()
        if not self.path.is_file():
            raise FileNotFoundError(f"{self.path} missing. Build MCUT or set COOKING_MCUT_LIBRARY")
        self.lib = C.CDLL(str(self.path))
        p, u, z = C.c_void_p, C.c_uint32, C.c_size_t
        signatures = {
            "mcCreateContext": [C.POINTER(p), u],
            "mcBindState": [p, u, z, p],
            "mcDispatch": [p, u, p, p, p, u, u, p, p, p, u, u],
            "mcGetConnectedComponents": [p, u, u, C.POINTER(p), C.POINTER(u)],
            "mcGetConnectedComponentData": [p, p, u, z, p, C.POINTER(z)],
            "mcReleaseConnectedComponents": [p, u, C.POINTER(p)],
            "mcReleaseContext": [p],
        }
        for name, signature in signatures.items():
            function = getattr(self.lib, name)
            function.argtypes, function.restype = signature, C.c_int

    @staticmethod
    def check(code, operation):
        if code:
            raise RuntimeError(f"MCUT {operation} returned {code}")

    def cut(self, mesh, quad, cut_id=1):
        vertices = np.ascontiguousarray(mesh.vertices, dtype=np.float64)
        faces = np.ascontiguousarray(mesh.triangles, dtype=np.uint32)
        quad = np.ascontiguousarray(quad, dtype=np.float64)
        if (
            vertices.ndim != 2
            or vertices.shape[1] != 3
            or quad.shape != (4, 3)
            or faces.ndim != 2
            or faces.shape[1] != 3
            or not faces.size
            or np.max(faces) >= len(vertices)
            or len(mesh.materials) != len(faces)
            or not np.isfinite(vertices).all()
            or not np.isfinite(quad).all()
        ):
            raise ValueError("Invalid triangular mesh or blade patch")
        cutter_faces = np.arange(4, dtype=np.uint32)
        cutter_sizes = np.array([4], dtype=np.uint32)
        context = C.c_void_p()
        self.check(self.lib.mcCreateContext(C.byref(context), 0), "create")

        def data(component, flag, dtype):
            size = C.c_size_t()
            self.check(
                self.lib.mcGetConnectedComponentData(context, component, flag, 0, None, C.byref(size)),
                "query size",
            )
            result = np.empty(size.value // np.dtype(dtype).itemsize, dtype=dtype)
            if result.size:
                self.check(
                    self.lib.mcGetConnectedComponentData(
                        context, component, flag, size.value, C.c_void_p(result.ctypes.data), None
                    ),
                    "query data",
                )
            return result

        try:
            epsilon = C.c_double(1e-8)
            self.check(
                self.lib.mcBindState(context, 1 << 10, C.sizeof(epsilon), C.byref(epsilon)), "precision"
            )
            flags = (1 << 1) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 15)
            self.check(
                self.lib.mcDispatch(
                    context,
                    flags,
                    C.c_void_p(vertices.ctypes.data),
                    C.c_void_p(faces.ctypes.data),
                    None,
                    len(vertices),
                    len(faces),
                    C.c_void_p(quad.ctypes.data),
                    C.c_void_p(cutter_faces.ctypes.data),
                    C.c_void_p(cutter_sizes.ctypes.data),
                    4,
                    1,
                ),
                "dispatch",
            )
            count = C.c_uint32()
            self.check(self.lib.mcGetConnectedComponents(context, 1, 0, None, C.byref(count)), "count")
            handles = (C.c_void_p * count.value)()
            if count.value:
                self.check(
                    self.lib.mcGetConnectedComponents(context, 1, count.value, handles, None),
                    "components",
                )
            fragments, details = [], []
            for handle in handles:
                seal = int(data(handle, 1 << 12, np.uint32)[0])
                if seal != 1:
                    continue
                xyz = data(handle, 1 << 2, np.float64).reshape(-1, 3)
                triangles = data(handle, 1 << 19, np.uint32).reshape(-1, 3)
                origins = data(handle, 1 << 20, np.uint32)
                materials = np.full(len(triangles), cut_id, dtype=np.int32)
                inherited = origins < len(faces)
                materials[inherited] = mesh.materials[origins[inherited]]
                fragment = Mesh(xyz, triangles, materials)
                location = int(data(handle, 1 << 10, np.uint32)[0])
                perturbation = data(handle, 1 << 4, np.float64)
                fragments.append(fragment)
                details.append(
                    {"location": location, "seal": seal, "perturbation": perturbation.tolist()}
                )
            if not fragments:
                return [mesh], {"intersected": False, "fragments": []}
            return fragments, {"intersected": True, "fragments": details}
        finally:
            self.lib.mcReleaseConnectedComponents(context, 0, None)
            self.lib.mcReleaseContext(context)


class Section:
    def __init__(self, vertices, triangles, frame, offset):
        n = frame[:, 0]
        signed = vertices @ n - offset
        edges = np.unique(
            np.sort(
                np.concatenate((triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]])),
                axis=1,
            ),
            axis=0,
        )
        a, b = edges.T
        crossing = signed[a] * signed[b] < 0
        a, b = a[crossing], b[crossing]
        points = (
            vertices[a] + (vertices[b] - vertices[a]) * (signed[a] / (signed[a] - signed[b]))[:, None]
        )
        points = np.concatenate((points, vertices[np.abs(signed) < 1e-10]))
        if len(points) < 3:
            raise ValueError("Cut plane does not intersect stock")
        xy = points @ frame[:, [1, 2]]
        centre = xy.mean(axis=0)
        angles = np.arctan2(xy[:, 1] - centre[1], xy[:, 0] - centre[0])
        self.polygon = xy[np.argsort(angles)]
        self.lower = float(xy[:, 1].min())
        self.upper = float(xy[:, 1].max())
        self.frame = frame
        self.offset = offset

    def edge_length(self, coordinate):
        a = self.polygon
        b = np.roll(a, -1, axis=0)
        selected = (a[:, 1] - coordinate) * (b[:, 1] - coordinate) < 0
        if not selected.any():
            return 0.0
        aa, bb = a[selected], b[selected]
        values = aa[:, 0] + (bb[:, 0] - aa[:, 0]) * (coordinate - aa[:, 1]) / (bb[:, 1] - aa[:, 1])
        return float(values.max() - values.min())
