"""Bound SDK BASE reference travel relative to the measured pose at the trigger.

No ROS, SDK or file I/O. All translations in mm, rotation vectors in radians.
"""
import numpy as np

from .gamepad_home import pose_delta

PAUSE_MM = .65
RESUME_MM = .48
ABORT_MM = .85
# Reserve headroom for receiver latency and the 250 ms watchdog.
LEAD_MM = .63
# Only a moving, joint-checked one-way wrist retreat can use this band.
FOLLOW_LEAD_MM = .75
FOLLOW_PAUSE_MM = .77
FOLLOW_SPEED = .25  # mm/s in the extra band, .75 + .25*(.25 + .08) < .85
MAX_FRAME_S = .18  # sender rejects gaps at or above this duration
MAX_SPEED = 1.
MAX_ROTATION = np.radians(.25)


class StartWindow:
    """Require 100 fresh stationary samples including J2, like the original jog."""
    def __init__(self):
        self.history = []

    def add(self, actual, reference, bias, j2):
        row = np.array([actual[:3,3], reference[:3,3], bias, j2], dtype=float)
        if row.shape != (4,3) or not np.isfinite(row).all():
            raise RuntimeError('起步反馈无效')
        if self.history and np.max(np.linalg.norm(row[:3]-self.history[0][:3], axis=1)) >= .1:
            raise RuntimeError('起步时实测、参考或关节偏差变化达到 0.1 mm')
        self.history.append(row)
        if len(self.history) >= 100:
            if np.ptp(np.asarray(self.history)[:,3,:],axis=0).max() >= .01:
                raise RuntimeError('J2 目标、实测或偏差不稳定')
            return True
        return False


class ReferencePath:
    """One fixed segment in reference space. Never integrate measured error."""
    def __init__(self, start, reference, goal, *, baseline=None, window=None):
        self.ref_start = reference.copy()
        self.offset = reference[:3,3] - start[:3,3]
        self.baseline = self.offset.copy() if baseline is None else baseline.copy()
        # A round trip retains the original reference bias across the turn.
        self.axis = goal[:3,3] + self.baseline - reference[:3,3]
        self.length = float(np.linalg.norm(self.axis))
        self.direction = self.axis / max(self.length, 1e-12)
        self.lead = float(self.offset @ self.direction)
        self.static_window = None
        if baseline is None and self.lead >= PAUSE_MM:
            if self.lead >= self.length or window is None or not window.matches(start, reference):
                raise RuntimeError(f'参考领先 {self.lead:.3f} mm，静态起点未经复核或参考已越过目标，禁止叠加指令')
            self.static_window = window
        self.rot = pose_delta(start, goal)[3:]
        self.sent = 0.
        self.paused = None
        self.lead_limit = LEAD_MM
        self.lag = 0.
        self.speed = 0.
        self.ramp = None
        self.distance = 0.

    def observe(self, actual, reference, now, *, following=False):
        shift = pose_delta(self.ref_start, reference)
        gap = reference[:3,3] - actual[:3,3]
        errors = np.array([gap-self.offset, gap-self.baseline])
        self.lag = np.linalg.norm(errors, axis=1).max()
        # Distance along the fixed line to each 3D lag limit. Reserve the
        # transverse component without counting it as additional axial travel.
        axial = errors @ self.direction
        lateral = errors - axial[:, None]*self.direction
        self.lead_limit = FOLLOW_LEAD_MM if following else LEAD_MM
        pause = FOLLOW_PAUSE_MM if following else PAUSE_MM
        lateral_sq = np.sum(lateral*lateral, axis=1)

        def remaining(radius):
            return float(np.min(np.sqrt(np.maximum(0., radius**2-lateral_sq)) - abs(axial)))

        self.normal_room = remaining(LEAD_MM)
        self.room = remaining(self.lead_limit) if following else self.normal_room
        self.distance = float(shift[:3] @ self.direction)
        # Reserve even increments not yet seen in the receiver FK.
        self.pending = max(0., self.sent - self.distance)
        self.turn = shift[3:]
        if self.lag >= ABORT_MM:
            raise RuntimeError(f'新增跟踪偏差 {self.lag:.3f} mm 达到 {ABORT_MM:g} mm')
        if not -.15 <= self.distance <= self.length+.15:
            raise RuntimeError('接收端参考越过固定行程范围')
        if np.linalg.norm(shift[:3]-self.distance*self.direction) >= .30:
            raise RuntimeError('接收端参考偏离固定直线')
        if self.paused is not None:
            if now-self.paused >= 1.:
                raise RuntimeError(f'暂停 1 秒仍未恢复，新增跟踪偏差 {self.lag:.3f} mm')
            if self.lag <= RESUME_MM:
                self.paused = None
                self.ramp = None
        elif self.lag >= pause:
            self.paused = now
            self.speed = 0.

    @property
    def headroom(self):
        return max(0., self.room-self.pending)

    def velocity(self, delta, tol, now):
        if self.paused is not None:
            return np.zeros(3), np.zeros(3)
        if self.ramp is None:
            self.ramp = now
        # Use the reference displacement, not wall-clock phase. A delayed sample
        # cannot cause a catch-up jump. No axial advance past the fixed goal.
        remaining = max(0., self.length-max(self.distance, self.sent))
        headroom = self.headroom
        actual_remaining = max(0., float(delta[:3]@self.direction))
        speed = min(MAX_SPEED, .15+1.35*(now-self.ramp), headroom/MAX_FRAME_S,
                    1.6*remaining, .8*actual_remaining)
        if self.lead_limit > LEAD_MM:
            # Only the increment beyond normal authority gets a new speed cap.
            normal_speed = max(0., self.normal_room-self.pending)/MAX_FRAME_S
            speed = min(speed, max(FOLLOW_SPEED, normal_speed))
        self.speed = speed if np.linalg.norm(delta[:3]) > tol[0] else 0.
        spin = np.zeros(3)
        angle = np.linalg.norm(delta[3:])
        if angle > np.radians(tol[1]):
            # Correct attitude drift only if the reference also needs rotation.
            direction = delta[3:]/angle
            left = max(0., min((self.rot-self.turn)@direction, angle))
            spin = direction * min(MAX_ROTATION, .8*left)
        return self.speed*self.direction, spin
