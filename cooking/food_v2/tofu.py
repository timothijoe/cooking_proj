"""Small-strain 3D Kelvin-Voigt solid with unilateral, frictionless punch contact."""

import itertools

import numpy as np
from scipy import sparse
from scipy.ndimage import map_coordinates
from scipy.sparse.linalg import splu

CORNERS = np.array(list(itertools.product((0, 1), repeat=3)))


def hex_stiffness(spacing, young, nu):
    """Trilinear brick, full 2x2x2 quadrature. Coordinates m, stiffness N/m."""
    lam = young * nu / ((1 + nu) * (1 - 2 * nu))
    mu = young / (2 * (1 + nu))
    D = np.diag([2 * mu] * 3 + [mu] * 3)
    D[:3, :3] += lam
    signs = 2 * CORNERS - 1
    ke = np.zeros((24, 24))
    for pt in signs / np.sqrt(3):
        b = np.zeros((6, 24))
        factors = 1 + signs * pt
        dx, dy, dz = (signs * factors.prod(1)[:, None] / factors / (4 * spacing)).T
        b[0, 0::3] = dx
        b[1, 1::3] = dy
        b[2, 2::3] = dz
        b[3, 0::3] = dy
        b[3, 1::3] = dx
        b[4, 0::3] = dz
        b[4, 2::3] = dx
        b[5, 1::3] = dz
        b[5, 2::3] = dy
        ke += b.T @ D @ b * spacing.prod() / 8
    return ke


class Tofu:
    """Condense the linear system onto just the candidate contact nodes."""

    def __init__(self, mesh, material, grid, probe_radius_mm, relaxation_s, max_travel_mm):
        self.grid = np.asarray(grid, int)
        self.tau = relaxation_s
        self.radius = probe_radius_mm / 1000
        self.stroke = max_travel_mm / 1000
        self.size = np.ptp(mesh.vertices, axis=0)
        if (
            np.any(self.grid < 4)
            or np.any(self.grid > 40)
            or np.any(self.grid % 2)
            or not 0 < self.radius < self.size[:2].min() / 2
            or not 0 <= self.tau < 2
            or not 0 < self.stroke <= self.size[2] * material.crush_strain
        ):
            raise ValueError("Unsupported grid, tooling or compression")
        self.step = self.size / self.grid
        self.shape = tuple(self.grid + 1)
        self.points = np.indices(self.shape).reshape(3, -1).T * self.step
        self.points[:, :2] -= self.size[:2] / 2
        self.surface = (mesh.vertices - mesh.vertices.min(0)) / self.step
        ids = np.arange(len(self.points)).reshape(self.shape)
        cells = ids[:-1, :-1, :-1].ravel()[:, None] + ids[tuple(CORNERS.T)]
        dof = (cells[:, :, None] * 3 + np.arange(3)).reshape(-1, 24)
        ke = hex_stiffness(self.step, material.young_pa, material.poisson)
        stiffness = sparse.coo_matrix(
            (
                np.tile(ke.ravel(), len(cells)),
                (np.repeat(dof, 24, axis=1).ravel(), np.tile(dof, (1, 24)).ravel()),
            ),
            shape=(3 * ids.size,) * 2,
        ).tocsc()
        free = np.flatnonzero(np.repeat(self.points[:, 2] > 0, 3))
        lu = splu(stiffness[free][:, free], permc_spec="MMD_AT_PLUS_A")
        r = np.linalg.norm(self.points[:, :2], axis=1)
        self.contacts = np.flatnonzero(
            (r <= self.radius) & np.isclose(self.points[:, 2], self.size[2])
        )
        # Slightly convex underside. Positive depth and pressure point downwards.
        self.gap = 0.001 * (r[self.contacts] / self.radius) ** 2
        self.tip = np.argmin(self.gap)
        active = self.contacts * 3 + 2
        rhs = np.zeros((len(free), len(active)))
        rhs[np.searchsorted(free, active), np.arange(len(active))] = -1
        influence = np.zeros((3 * ids.size, len(active)))
        influence[free] = lu.solve(rhs)
        self.compliance = -influence[active]
        self.influence = influence
        self.prev = np.zeros(len(active))

    def advance(self, travel, dt):
        """Backward Euler with an active-set solve. Return nodal displacement and reaction."""
        if dt <= 0 or not np.isfinite(travel) or travel > self.stroke + 1e-10:
            raise ValueError("Invalid step")
        decay = self.tau / (self.tau + dt)
        history = decay * self.prev
        rhs = (travel - self.gap - self.compliance @ history) / (1 - decay)
        active = rhs > 0
        pressure = np.zeros_like(rhs)
        for _ in range(len(rhs) * 2):
            pressure[:] = 0
            pressure[active] = np.linalg.solve(self.compliance[np.ix_(active, active)], rhs[active])
            if pressure.min() < -1e-10:
                active[pressure.argmin()] = False
                continue
            missed = rhs - self.compliance @ pressure
            if missed.max() <= 1e-10:
                break
            active[missed.argmax()] = True
        else:
            raise RuntimeError("Contact solve did not converge")
        pressure = np.maximum(pressure, 0)
        self.prev = history + (1 - decay) * pressure
        u = (self.influence @ self.prev).reshape(-1, 3)
        if np.any(-u[self.contacts, 2] + self.gap < travel - 1e-9):
            raise RuntimeError("Contact penetration")
        return u, float(pressure.sum())

    def deform(self, vertices, u):
        field = u.reshape(*self.shape, 3)
        return vertices + np.column_stack(
            [
                map_coordinates(field[..., i], self.surface.T, order=1, mode="nearest")
                for i in range(3)
            ]
        )


def experiment(mesh, material, config, rate=25):
    body = Tofu(mesh, material, **config)
    # Light contact, release, a deeper press and a final free recovery.
    times = np.array([0, 0.6, 1.8, 2.45, 2.85, 3.35, 4.0, 4.6, 6.3, 7.25, 7.6, 8.3, 10.0])
    strokes = np.array(
        [
            -4.0,
            0.0,
            config["max_travel_mm"] * 0.5,
            config["max_travel_mm"] * 0.5,
            0.0,
            -4.0,
            -4.0,
            0.0,
            config["max_travel_mm"],
            config["max_travel_mm"],
            0.0,
            -5.0,
            -5.0,
        ]
    )
    samples = []
    for i in range(10 * rate):
        t = i / rate
        j = np.searchsorted(times, t, side="right") - 1
        s = (t - times[j]) / (times[j + 1] - times[j])
        travel = strokes[j] + (strokes[j + 1] - strokes[j]) * s * s * (3 - 2 * s)
        u, force = body.advance(travel / 1000, 1 / rate)
        samples.append((t, travel, force, -u[body.contacts[body.tip], 2] * 1000, u.copy()))
    trace = np.array([r[:4] for r in samples])
    displacements = np.array([r[-1] for r in samples])
    return body, trace, displacements
