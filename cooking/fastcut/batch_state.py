"""Cached native rigid-body tensor reads, invalidated only by topology changes."""

import numpy as np


class BatchBodyState:
    def __init__(self, simulation_factory, pattern):
        self.simulation_factory = simulation_factory
        self.simulation = None
        self.pattern = pattern
        self.view = None
        self.rebuilds = 0
        self.reads = 0

    def invalidate(self):
        self.view = None
        self.simulation = None

    def read(self, expected=None):
        if self.view is None:
            self.simulation = self.simulation_factory()
            self.view = self.simulation.create_rigid_body_view(self.pattern)
            self.rebuilds += 1
        paths = list(self.view.prim_paths)
        if expected is not None and set(paths) != set(expected):
            self.view = None
            raise RuntimeError("Native batch membership differs from active food registry")
        poses = np.array(self.view.get_transforms(), copy=True)
        velocities = np.array(self.view.get_velocities(), copy=True)
        if poses.shape != (len(paths), 7) or velocities.shape != (len(paths), 6):
            raise RuntimeError("Invalid native batch shape")
        if not np.isfinite(poses).all() or not np.isfinite(velocities).all():
            raise RuntimeError("Nonfinite native food state")
        self.reads += 1
        return {path: (poses[i], velocities[i]) for i, path in enumerate(paths)}
