"""Portable joint-only replay controller. No simulator or contact API imports."""
import numpy as np


PHASES = ('APPROACH', 'ESTABLISH_SUPPORT', 'SUPPORT_RETREAT',
          'RELEASE_MOVE', 'RESEAT', 'SETTLE', 'HOLD')


class JointReplayController:
    dt = .02
    residual_limit = .02
    filter_alpha = .2
    slew_limit = .035
    tracking_limit = .15
    max_wait_steps = 100
    observation_size = 12 + 12 + len(PHASES) + 3

    def __init__(self, targets, phases, main_indices, limits):
        self.targets = np.asarray(targets, dtype=float)
        self.phases = np.asarray(phases, dtype=int)
        self.main = np.asarray(main_indices, dtype=int)
        self.limits = np.asarray(limits, dtype=float)
        if (self.targets.ndim != 2 or self.targets.shape[1] != 27
                or self.phases.shape != (len(self.targets),) or len(self.targets) < 2
                or self.main.shape != (12,) or len(set(self.main)) != 12
                or np.any((self.main < 0) | (self.main >= 27))
                or self.limits.shape != (27, 2)
                or np.any(self.limits[:, 0] >= self.limits[:, 1])
                or not np.isfinite(self.targets).all() or not np.isfinite(self.limits).all()
                or np.any((self.phases < 0) | (self.phases >= len(PHASES)))
                or np.any(self.targets < self.limits[:, 0]-1e-8)
                or np.any(self.targets > self.limits[:, 1]+1e-8)):
            raise ValueError('invalid reference contract')
        # MCP flexion, MCP abduction, PIP, DIP, repeated per main finger.
        self.mapping = np.tile([.5, 0., 1., .5], 3)

    def reset(self, initial_target):
        self.command = self._joints(initial_target).copy()
        self.index = self.wait_steps = 0
        self.previous = np.zeros(3)
        self.filtered = np.zeros(3)
        self.done = False
        self.fault = ''

    @staticmethod
    def _joints(q):
        q = np.asarray(q, dtype=float)
        if q.shape != (27,) or not np.isfinite(q).all():
            raise ValueError('expected 27 finite joint positions')
        return q

    def observation(self, q):
        q = self._joints(q)
        phase = np.eye(len(PHASES))[self.phases[min(self.index, len(self.targets)-1)]]
        return np.r_[q[self.main]/np.pi,
                     np.clip((self.command[self.main]-q[self.main])/.1, -5, 5),
                     phase, self.previous].astype(np.float32)

    def advance(self, q, action):
        q = self._joints(q)
        action = np.asarray(action, dtype=float)
        if action.shape != (3,) or not np.isfinite(action).all():
            raise ValueError('expected three finite residual actions')
        if self.done or self.fault:
            return self.command.copy()
        # Gate phase boundaries (including completion) using joints only.
        boundary = (self.index > 0 and
                    (self.phases[self.index] != self.phases[self.index-1]
                     or self.index == len(self.targets)-1))
        if boundary and np.max(np.abs(self.command-q)) > self.tracking_limit:
            self.wait_steps += 1
            if self.wait_steps >= self.max_wait_steps:
                self.fault = 'joint_tracking_timeout'
            return self.command.copy()
        self.wait_steps = 0
        self.previous = np.clip(action, -1, 1)
        self.filtered += self.filter_alpha*(self.previous-self.filtered)
        goal = self.targets[self.index].copy()
        goal[self.main] += np.repeat(self.filtered, 4)*self.mapping*self.residual_limit
        self.command = np.clip(self.command+np.clip(goal-self.command,
                              -self.slew_limit, self.slew_limit), *self.limits.T)
        self.index += 1
        self.done = self.index == len(self.targets)
        return self.command.copy()
