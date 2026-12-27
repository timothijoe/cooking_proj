"""Hollow V5 peppers. Geometry in mm during construction, SI at the bench boundary."""

import numpy as np
import shapely
from scipy import ndimage

from ..cutting.geometry import Mesh, closed, ellipsoid, mass_properties
from ..food.response import intervals


def hollow(stock, wall_mm, rib_depth, pitch=0.75):
    """Erode the measured envelope, ray-march toward its wall, keep the stem solid."""
    if not (3 <= wall_mm <= 10 and 0 <= rib_depth <= 6):
        raise ValueError("Unsupported wall or rib thickness")
    v = stock.vertices * 1000
    original = Mesh(v, stock.triangles, stock.materials)
    low, high = v.min(0), v.max(0)
    start = low - 2.37 * pitch
    shape = np.ceil((high - start) / pitch).astype(int) + 3
    inside = np.zeros(shape, bool)
    # Rasterize each cross-section with the same odd/even rule used for cutting.
    for i in range(3, shape[0] - 3):
        x = start[0] + i * pitch
        if x >= high[0]:
            continue
        try:
            rays, _dx = intervals(original, 0, x, shape[1] * 2)
        except ValueError as exc:
            if "misses" in str(exc) or "Empty" in str(exc):
                continue
            raise
        yi = np.rint((rays[:, 0] - start[1]) / pitch).astype(int)
        zi = np.ceil((rays[:, 1:] - start[2]) / pitch).astype(int)
        for j, (a, b) in zip(yi, zi):
            inside[i, j, a:b] = True
    dist = ndimage.gaussian_filter(ndimage.distance_transform_edt(inside) * pitch, 1.35)
    center = start + np.array(ndimage.maximum_position(dist)) * pitch
    sphere = ellipsoid(radii=(1, 1, 1), centre=(0, 0, 0), rings=52, segments=100)
    directions = sphere.vertices
    theta = np.arctan2(directions[:, 1], directions[:, 0])
    ribs = (0.5 + 0.5 * np.cos(3 * theta + 0.7)) ** 7 * (1 - directions[:, 2] ** 2)
    target = wall_mm + rib_depth * ribs + 4.5 * np.maximum(directions[:, 2], 0) ** 10

    def clearance(points):
        return ndimage.map_coordinates(dist, ((points - start) / pitch).T, order=1)

    if clearance(center[None])[0] <= target.max():
        raise ValueError("No usable core")
    lower = np.zeros(len(directions))
    upper = np.full_like(lower, np.linalg.norm(high - low))
    for _ in range(20):
        mid = (lower + upper) * 0.5
        valid = clearance(center + directions * mid[:, None]) >= target
        lower = np.where(valid, mid, lower)
        upper = np.where(valid, upper, mid)
    cavity = center + directions * lower[:, None]
    # Check the triangles too, including the sides of the inward folds.
    if clearance(cavity[sphere.triangles].mean(1)).min() < wall_mm - 1.5:
        raise ValueError("Inner surface breaks through the wall")
    inner_faces = sphere.triangles[:, ::-1] + len(v)
    shell = Mesh(
        np.vstack([stock.vertices, cavity / 1000]),
        np.vstack([stock.triangles, inner_faces]),
        np.r_[stock.materials, np.full(len(inner_faces), 2, np.int32)],
    )
    if not closed(shell) or not (
        0 < mass_properties(shell)["volume"] < mass_properties(stock)["volume"]
    ):
        raise ValueError("Invalid hollow shell")
    return shell


class ShellCutter:
    """Clip along Y and triangulate nested loops with holes, retaining inner-wall tags."""

    def cut(self, mesh, quad):
        plane = quad[0, 1]
        if np.ptp(quad[:, 1]) > 1e-9:
            raise ValueError("Expected a constant Y section")
        v = mesh.vertices
        side = v[:, 1] - plane
        if np.min(np.abs(side)) < 1e-10:
            raise ValueError("Plane coincides with a vertex")
        faces = mesh.triangles
        cuts = side[faces] > 0
        mixed = cuts.any(1) & ~cuts.all(1)
        xyz = list(v)
        cache = {}

        def intersection(a, b):
            key = tuple(sorted((int(a), int(b))))
            if key not in cache:
                ab = v[b] - v[a]
                point = v[a] - ab * side[a] / ab[1]
                point[1] = plane
                cache[key] = len(xyz)
                xyz.append(point)
            return cache[key]

        lines = []
        subsets = []
        for positive in [False, True]:
            keep = (cuts == positive).all(1)
            subfaces = faces[keep].tolist()
            tags = mesh.materials[keep].tolist()
            for tri, tag in zip(faces[mixed], mesh.materials[mixed]):
                ids = []
                pair = []
                for a, b in zip(tri, np.roll(tri, -1)):
                    if (side[a] > 0) == positive:
                        ids.append(int(a))
                    if (side[a] > 0) != (side[b] > 0):
                        i = intersection(a, b)
                        pair.append(i)
                        ids.append(i)
                if not positive:
                    lines.append(pair)
                for j in range(2, len(ids)):
                    subfaces.append([ids[0], ids[j - 1], ids[j]])
                    tags.append(int(tag))
            subsets.append((subfaces, tags))
        points = np.asarray(xyz)
        uv = points[:, [0, 2]]
        region = shapely.build_area(shapely.multilinestrings(uv[np.asarray(lines)]))
        if region.is_empty or not region.is_valid:
            raise ValueError("Invalid cap")
        by_position = {tuple(uv[i]): i for i in cache.values()}
        cap = []
        for tri in shapely.get_parts(shapely.constrained_delaunay_triangles(region)):
            a, b, c = [by_position[xy] for xy in list(tri.exterior.coords)[:3]]
            # Negative Y side needs cap normal +Y.
            if np.cross(points[b] - points[a], points[c] - points[a])[1] < 0:
                b, c = c, b
            cap.append([a, b, c])
        parts = []
        for sign, (fs, tags) in enumerate(subsets):
            fs.extend(np.asarray(cap)[:, :: -1 if sign else 1].tolist())
            used, indices = np.unique(fs, return_inverse=True)
            tags.extend([1] * len(cap))
            part = Mesh(points[used], indices.reshape(-1, 3), np.asarray(tags))
            if not closed(part):
                raise ValueError("Unsealed pepper split")
            parts.append(part)
        self.parts = parts
        return parts, {"intersected": True, "fragments": [{"perturbation": [0, 0, 0]}] * 2}
