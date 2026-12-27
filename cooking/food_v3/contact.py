"""A moving base and a deforming Kelvin-Voigt block under three glove surfaces."""

from functools import lru_cache

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import splu
from scipy.spatial import ConvexHull

from ..food_v2.tofu import CORNERS, hex_stiffness


@lru_cache(maxsize=3)
def matrices(size, grid, young, poisson):
    shape = np.array(grid) + 1
    spacing = np.array(size) / grid
    points = np.indices(shape).reshape(3, -1).T * spacing
    points[:, :2] -= np.array(size[:2]) / 2
    ids = np.arange(len(points)).reshape(shape)
    cells = ids[:-1, :-1, :-1].ravel()[:, None] + ids[tuple(CORNERS.T)]
    dofs = (cells[:, :, None] * 3 + np.arange(3)).reshape(-1, 24)
    ke = hex_stiffness(spacing, young, poisson)
    K = sparse.coo_matrix(
        (
            np.tile(ke.ravel(), len(cells)),
            (np.repeat(dofs, 24, axis=1).ravel(), np.tile(dofs, (1, 24)).ravel()),
        ),
        shape=(3 * ids.size,) * 2,
    ).tocsc()
    free = np.flatnonzero(np.repeat(points[:, 2] > 0, 3))
    lu = splu(K[free][:, free], permc_spec="MMD_AT_PLUS_A")
    top = ids[:, :, -1].ravel()
    active = top * 3 + 2
    influence = np.zeros((3 * len(points), len(top)))
    for a in range(0, len(top), 32):
        block = active[a : a + 32]
        rhs = np.zeros((len(free), len(block)))
        rhs[np.searchsorted(free, block), np.arange(len(block))] = -1
        influence[free, a : a + len(block)] = lu.solve(rhs)
    return points, top, influence, -influence[active]


class Contact:
    def __init__(self, size, material, config):
        self.size = np.array(size)
        self.mat = material
        self.config = config
        self.grid = np.array(config["grid"])
        if (
            self.grid.shape != (3,)
            or self.grid.dtype.kind not in "iu"
            or np.any((self.grid < 4) | (self.grid > 36))
        ):
            raise ValueError("Unsupported contact grid")
        for field in ("glove_foundation_n_m3", "tangent_n_m", "glove_mu", "relaxation_s"):
            if not 0 < config[field] < np.inf:
                raise ValueError(f"Invalid contact parameter {field}")
        self.points, self.ids, self.G, self.C = matrices(
            tuple(size), tuple(self.grid), material.young_pa, material.poisson
        )
        self.xy = self.points[self.ids, :2]
        self.prev = np.zeros(len(self.ids))
        self.pad_k = config["glove_foundation_n_m3"] * np.prod(self.size[:2] / self.grid[:2])
        # Boundary nodes represent half the surface patch in each boundary direction.
        edges = np.isclose(abs(self.xy), self.size[:2] / 2).sum(1)
        self.pad_k = self.pad_k * 0.5**edges
        self.rot = np.eye(2)
        self.q = np.zeros(3)
        self.vel = np.zeros(3)
        self.radius = np.linalg.norm(self.size[:2]) / np.sqrt(12)
        self.shear = np.zeros((3, 2))

    def solve(self, depths, dt):
        alpha = dt / (dt + self.config["relaxation_s"])
        past = (1 - alpha) * self.prev
        who = depths.argmax(0)
        need = depths.max(0) - self.C @ past
        selected = np.flatnonzero(need > 0)
        pressure = np.zeros_like(need)
        if len(selected):
            # The elastic glove and tofu deform in series. Contact cannot pull.
            A = alpha * self.C[np.ix_(selected, selected)] + np.diag(1 / self.pad_k[selected])
            b = need[selected]
            active = np.ones(len(b), bool)
            p = np.zeros_like(b)
            for _ in range(30):
                p[:] = 0
                p[active] = np.linalg.solve(A[np.ix_(active, active)], b[active])
                if p.min() < -1e-10:
                    active[p < 0] = False
                    continue
                if (A @ p - b).min() >= -1e-10:
                    break
                active[A @ p < b - 1e-10] = True
            else:
                raise RuntimeError("Active set did not converge")
            pressure[selected] = np.maximum(0, p)
        self.prev = past + alpha * pressure
        loads = np.bincount(who, weights=pressure, minlength=3)
        centers = np.column_stack(
            [np.bincount(who, weights=pressure * x, minlength=3) for x in self.xy.T]
        )
        centers /= np.maximum(loads, 1e-12)[:, None]
        return loads, centers

    def field(self):
        return (self.G @ self.prev).reshape(-1, 3)

    def planar(self, loads, centers, delta, dt, push):
        """Tangential finger springs and a Coulomb friction ellipsoid on the board."""
        xy = centers @ self.rot.T
        movement = (self.vel[:2] + self.vel[2] * np.column_stack([-xy[:, 1], xy[:, 0]])) * dt
        k = self.config["tangent_n_m"]
        shear = (self.shear + delta - movement) * k
        bounds = self.config["glove_mu"] * loads
        shear *= np.minimum(1, bounds / np.maximum(np.linalg.norm(shear, axis=1), 1e-15))[:, None]
        self.shear = shear / k
        torque = (xy[:, 0] * shear[:, 1] - xy[:, 1] * shear[:, 0]).sum()
        generalized = np.r_[shear.sum(0) + [0, push], torque / self.radius]
        friction = self.mat.board_mu * (self.mat.mass_kg * 9.81 + loads.sum())
        self.margin = friction - np.linalg.norm(generalized)
        scale = np.array([1.0, 1.0, self.radius])
        free = self.vel * scale + dt * generalized / self.mat.mass_kg
        drag = friction * dt / self.mat.mass_kg
        self.vel = free * max(0, 1 - drag / max(np.linalg.norm(free), 1e-15)) / scale
        self.q += self.vel * dt
        c, s = np.cos(self.q[2]), np.sin(self.q[2])
        self.rot = np.array([[c, -s], [s, c]])
        return shear


def hull_planes(vertices):
    """Reduce nearly coplanar facets while preserving the support function."""
    hull = ConvexHull(vertices)
    n = hull.equations[:, :3]
    _, idx = np.unique(n.round(1), axis=0, return_index=True)
    normals = n[idx]
    return normals, (normals @ vertices.T).max(1)


def underside(planes, rotation, offset, xy):
    """Vertical ray intersections with a distal collision hull. Coordinates in metres."""
    n, h = planes
    normals = n @ rotation.T
    cand = np.max(np.abs(xy - offset[:2]), axis=1) < 0.011
    low = np.full(len(xy), np.inf)
    if not cand.any():
        return low
    facing = normals[:, 2] < -1e-7
    above = normals[:, 2] > 1e-7
    rhs = h[:, None] - normals[:, :2] @ (xy[cand] - offset[:2]).T
    bot = np.max(rhs[facing] / normals[facing, 2:3], axis=0)
    top = np.min(rhs[above] / normals[above, 2:3], axis=0)
    side_ok = np.all(rhs[~(above | facing)] >= -1e-12, axis=0)
    low[cand] = np.where((bot <= top) & side_ok, offset[2] + bot, np.inf)
    return low
