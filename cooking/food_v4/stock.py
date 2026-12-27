"""Update the elastic domain on a measured, planar, mass-conserving split."""

from dataclasses import replace

import numpy as np

from ..cutting.geometry import mass_properties
from ..food_v3.contact import Contact


class Stock(Contact):
    normal = 0.0
    lateral = 0.0

    def planar(self, loads, centers, delta, dt, push):
        # Opposite face loads approximately cancel on the uncut stock. Include the
        # residual with blade wander and add the blade normal to the board reaction.
        # As in V3, out-of-plane motion of the base is constrained.
        xy = centers @ self.rot.T
        movement = (self.vel[:2] + self.vel[2] * np.column_stack([-xy[:, 1], xy[:, 0]])) * dt
        k = self.config["tangent_n_m"]
        shear = (self.shear + delta - movement) * k
        bounds = self.config["glove_mu"] * loads
        shear *= np.minimum(1, bounds / np.maximum(np.linalg.norm(shear, axis=1), 1e-15))[:, None]
        self.shear = shear / k
        torque = (xy[:, 0] * shear[:, 1] - xy[:, 1] * shear[:, 0]).sum()
        generalized = np.r_[shear.sum(0) + [0, push + self.lateral], torque / self.radius]
        friction = self.mat.board_mu * (self.mat.mass_kg * 9.81 + loads.sum() + self.normal)
        self.margin = friction - np.linalg.norm(generalized)
        scale = np.array([1.0, 1.0, self.radius])
        free = self.vel * scale + dt * generalized / self.mat.mass_kg
        drag = friction * dt / self.mat.mass_kg
        self.vel = free * max(0, 1 - drag / max(np.linalg.norm(free), 1e-15)) / scale
        self.q += self.vel * dt
        c, s = np.cos(self.q[2]), np.sin(self.q[2])
        self.rot = np.array([[c, -s], [s, c]])
        return shear

    def remesh(self, old_mesh, new_mesh):
        old_y = old_mesh.vertices[:, 1].min()
        new_y = new_mesh.vertices[:, 1].min()
        advance = np.array([0.0, (new_y - old_y) / 2])
        ratio = mass_properties(new_mesh)["volume"] / mass_properties(old_mesh)["volume"]
        size = np.ptp(new_mesh.vertices, axis=0)
        grid = self.grid.copy()
        grid[1] = round(size[1] * grid[1] / self.size[1])
        new = Stock(
            size,
            replace(self.mat, mass_kg=float(self.mat.mass_kg * ratio)),
            {**self.config, "grid": grid.tolist()},
        )
        new.rot = self.rot.copy()
        new.q = self.q.copy()
        new.q[:2] += self.rot @ advance - advance
        new.vel = self.vel.copy()
        new.vel[:2] += self.vel[2] * (self.rot @ np.array([-advance[1], 0.0]))
        new.shear = self.shear.copy()
        # Conservatively distribute the memory of compressive nodal loads.
        uv = ((self.xy - advance) / new.size[:2] + 0.5) * new.grid[:2]
        use = self.prev > 1e-15
        if np.any(uv[use] < -1e-6) or np.any(uv[use] > new.grid[:2] + 1e-6):
            raise RuntimeError("Cut reached a loaded finger region")
        uv = np.clip(uv, 0, new.grid[:2])
        lo = np.minimum(uv.astype(int), new.grid[:2] - 1)
        w = uv - lo
        for i, j in ((0, 0), (0, 1), (1, 0), (1, 1)):
            weight = np.abs(1 - i - w[:, 0]) * np.abs(1 - j - w[:, 1])
            np.add.at(
                new.prev, (lo[:, 0] + i) * (new.grid[1] + 1) + lo[:, 1] + j, self.prev * weight
            )
        return new, advance
