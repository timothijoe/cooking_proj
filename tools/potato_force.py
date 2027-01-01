"""Force feedback for the offline index-first potato task. Units: N, mm, seconds."""

import mujoco as mj
import numpy as np
from .potato_cut import STEP, SUPPORT, b
from cooking.real.cplus_gait import _stroke


class PadForce:
    def __init__(self, targets=(0.27, 0.34, 0.26), gain=24.0):
        self.targets = np.array(targets)
        self.gain = gain
        self.offset = np.zeros(3)
        self.filtered = np.zeros(3)
        self.history = []

    def depths(self, phase, u, last, clock):
        """Integrate previous mean loads. Freeze swing and knife-guiding joints' offsets."""
        last = np.asarray(last, float)
        if last.shape != (3,) or not np.isfinite(last).all() or (last < 0).any():
            raise ValueError("Invalid simulated loads")
        self.filtered += 0.4 * (last - self.filtered)
        active = np.ones(3, dtype=bool)
        if phase == "approach" and clock < 0.7:
            active[:] = False
        if phase in SUPPORT:
            if u < 99.99:
                active[:] = False
                active[SUPPORT[phase]] = True
        if phase in ("align", "down", "up"):
            active[1] = False
        desired = self.targets.copy()
        if phase == "pair":
            desired[0] += 0.15
        if phase == "down":
            desired[[0, 2]] += 0.12 * np.clip((u - 0.4) / 0.35, 0, 1)
        if phase == "up" and u < 0.25:
            desired[[0, 2]] += 0.12
        error = desired - self.filtered
        speed = np.clip(self.gain * error, -5.0, 9.0)
        speed[~active] = 0.0
        self.offset = np.clip(self.offset + STEP * speed, -1.8, 2.8)
        depths = self.offset.copy()
        if phase in SUPPORT:
            swing = [i for i in range(3) if i not in SUPPORT[phase]]
            rise = _stroke(u / 20) - _stroke((u - 80) / 20)
            depths[swing] -= rise * np.maximum(0, depths[swing])
        # Log the stored correction, not the temporary unloading during swing.
        self.history.append(np.r_[self.filtered, self.offset, active])
        return depths

    def update(self, m, d, phase, u, last, clock):
        depths = self.depths(phase, u, last, clock)
        delta = np.zeros(20)
        if clock >= 0.7:
            jac = np.zeros((3, m.nv))
            for i, digit in enumerate(b.DIGITS):
                g = m.geom(digit + "_tip_sensor_frame").id
                mj.mj_jac(m, d, jac, None, d.geom_xpos[g], m.geom_bodyid[g])
                j = 6 + 4 * i
                J = jac[:, j : j + 4] * 1000
                delta[j - 2 : j + 2] = J.T @ np.linalg.solve(
                    J @ J.T + np.eye(3) * 0.1, [0, 0, -depths[i]]
                )
        return delta
