"""Portable MIT_V2 position-error contact probe; no simulator or SDK dependency.

The detector consumes commanded/measured angles and velocities, never torque
or reference contact force. Profiles and free-motion calibration are specific
to one finger, wrist fixture, hand covering and gain configuration.
"""

from dataclasses import asdict, dataclass
import hashlib
import json

import numpy as np


FINGER_INDICES = {"index": (4, 5, 6, 7), "middle": (8, 9, 10, 11), "ring": (12, 13, 14, 15)}


def vec(value, n=4):
    out = np.asarray(value, dtype=float)
    if out.shape != (n,) or not np.isfinite(out).all():
        raise ValueError(f"Expected {n} finite values")
    return out


@dataclass
class Profile:
    finger: str = "index"
    kp: tuple = (.5, .5, .5, .5)
    kd: tuple = (.02, .02, .02, .02)
    effort_limit: tuple = (.08, .08, .08, .08)
    direction: tuple = (1., 0., .6, .3)
    travel_rad: float = .22
    speed_rad_s: float = .1
    settle_s: float = .6
    hold_s: float = 1.2
    on_s: float = .025
    off_s: float = .025
    max_gap_s: float = .03
    error_abort_rad: float = .18
    simulation_only: bool = True
    serial_number: str = ""
    fixture_id: str = "simulation-fixed-wrist"

    def __post_init__(self):
        if self.finger not in FINGER_INDICES:
            raise ValueError("Select index, middle or ring")
        for name in ("kp", "kd", "effort_limit"):
            a = vec(getattr(self, name))
            if np.any(a <= 0):
                raise ValueError(f"{name} must be positive")
        if np.linalg.norm(vec(self.direction)) < 1e-6:
            raise ValueError("A closing direction is required")
        for name in ("travel_rad", "speed_rad_s", "settle_s", "hold_s", "on_s", "off_s", "max_gap_s", "error_abort_rad"):
            value = getattr(self, name)
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"Invalid {name}")

    @property
    def unit(self):
        a = vec(self.direction)
        return a / np.linalg.norm(a)

    @property
    def signature(self):
        return hashlib.sha256(json.dumps(asdict(self), sort_keys=True).encode()).hexdigest()


@dataclass
class Sample:
    time_s: float
    q: np.ndarray
    velocity: np.ndarray
    target: np.ndarray
    target_velocity: np.ndarray
    valid: bool = True
    limited: bool = False


@dataclass
class Calibration:
    profile_signature: str
    origin: list
    coefficients: list
    on_rad: float
    off_rad: float
    free_error_p995_rad: float

    @classmethod
    def fit(cls, profile, origin, samples):
        if len(samples) < 100:
            raise ValueError("At least 100 known-free samples are required")
        origin = vec(origin)
        if any(not s.valid or s.limited for s in samples):
            raise ValueError("Invalid or limited free-motion calibration")
        x = np.array([basis(profile, origin, s) for s in samples])
        y = np.array([(s.target - s.q) @ profile.unit for s in samples])
        if np.ptp(x[:, 1]) < .8 * profile.travel_rad:
            raise ValueError("Free-motion calibration must cover the intended travel")
        coef = np.linalg.solve(x.T @ x + np.eye(3) * 1e-6, x.T @ y)
        residual = y - x @ coef
        bound = float(np.quantile(np.abs(residual), .995))
        # Fixed angular margins, not optimized against contact labels.
        on, off = max(.012, bound + .008), max(.004, bound + .002)
        if on >= profile.error_abort_rad * .7:
            raise ValueError("Free tracking error leaves insufficient contact detection margin")
        return cls(profile.signature, origin.tolist(), coef.tolist(), on, off, bound)


def basis(profile, origin, sample):
    return np.array([1., (vec(sample.target) - origin) @ profile.unit,
                     vec(sample.target_velocity) @ profile.unit])


class Detector:
    def __init__(self, profile, calibration):
        if profile.signature != calibration.profile_signature:
            raise ValueError("Calibration/profile mismatch: repeat free-motion calibration")
        self.profile, self.calibration = profile, calibration
        self.state = "UNKNOWN"
        self.last_time = None
        self.pending = None
        self.pending_since = None
        self.good_since = None

    def update(self, sample):
        p, c = self.profile, self.calibration
        now = float(sample.time_s)
        if not np.isfinite(now):
            raise ValueError("Invalid sample timestamp")
        for a in (sample.q, sample.velocity, sample.target, sample.target_velocity):
            vec(a)
        dt = None if self.last_time is None else now - self.last_time
        self.last_time = now
        progress = (sample.target - c.origin) @ p.unit
        error = sample.target - sample.q
        reason = None
        if not sample.valid:
            reason = "invalid_feedback"
        elif sample.limited:
            reason = "output_or_joint_limit"
        elif dt is not None and (dt <= 0 or dt > p.max_gap_s):
            reason = "timestamp_gap"
        elif not -.005 <= progress <= p.travel_rad + .005:
            reason = "outside_calibrated_travel"
        elif np.linalg.norm(sample.target - c.origin - progress * p.unit) > .005:
            reason = "outside_calibrated_path"
        elif np.linalg.norm(sample.target_velocity) > p.speed_rad_s * 1.01:
            reason = "outside_calibrated_speed"
        elif np.max(np.abs(error)) > p.error_abort_rad:
            reason = "excess_position_error"
        expected = basis(p, np.asarray(c.origin), sample) @ c.coefficients
        residual = float(error @ p.unit - expected)
        if reason:
            self.state, self.pending, self.good_since = "UNKNOWN", None, None
            return {"state": self.state, "residual_rad": residual, "reason": reason}
        if self.good_since is None:
            self.good_since = now
        # Reacquire from UNKNOWN; never interpret missing data as release.
        desired = "CONTACT" if residual >= c.on_rad else "FREE" if residual <= c.off_rad else self.state
        if desired != self.state and desired != "UNKNOWN":
            if self.pending != desired:
                self.pending, self.pending_since = desired, now
            wait = p.on_s if desired == "CONTACT" else p.off_s
            if now - self.pending_since >= wait - 1e-9:
                self.state, self.pending = desired, None
        else:
            self.pending = None
        return {"state": self.state, "residual_rad": residual, "reason": None}


class Probe:
    """Bounded slow approach -> freeze commanded preload -> retract.

    Start at measured angles. A detected release during HOLD triggers retreat;
    it does not chase the departing object. No force truth enters this machine.
    """

    def __init__(self, profile, origin):
        self.profile, self.origin = profile, vec(origin).copy()
        self.stage, self.reason = "SETTLE", None
        self.start = self.stage_start = self.last = None
        self.distance = 0.
        self.first_contact = None

    def step(self, now, observation):
        p = self.profile
        if self.start is None:
            self.start = self.stage_start = self.last = now
        dt = now - self.last
        self.last = now
        if dt < 0 or dt > p.max_gap_s or observation.get("reason"):
            self.stage, self.reason = "FAULT", observation.get("reason") or "control_gap"
        if now - self.start > 2 * p.travel_rad / p.speed_rad_s + p.settle_s + p.hold_s + 2:
            self.stage, self.reason = "FAULT", "trial_timeout"
        velocity = 0.
        if self.stage == "SETTLE" and now - self.stage_start >= p.settle_s:
            if observation["state"] != "FREE":
                self.stage, self.reason = "FAULT", "start_not_free"
            else:
                self.stage, self.stage_start = "APPROACH", now
        if self.stage == "APPROACH":
            if observation["state"] == "CONTACT":
                self.stage, self.stage_start, self.first_contact = "HOLD", now, now
            elif self.distance >= p.travel_rad:
                self.stage, self.reason = "RETRACT", "no_contact"
            else:
                old = self.distance
                self.distance = min(p.travel_rad, self.distance + p.speed_rad_s * dt)
                velocity = (self.distance - old) / dt if dt else 0.
        elif self.stage == "HOLD":
            if observation["state"] == "FREE":
                self.stage, self.reason = "RETRACT", "contact_released"
            elif now - self.stage_start >= p.hold_s:
                self.stage, self.reason = "RETRACT", "hold_complete"
        if self.stage == "RETRACT":
            old = self.distance
            self.distance = max(0., self.distance - p.speed_rad_s * dt)
            velocity = (self.distance - old) / dt if dt else 0.
            if self.distance == 0:
                self.stage = "DONE"
        return self.origin + self.distance * p.unit, velocity * p.unit


def mit_torque(profile, sample, feedforward=None):
    """Physical-unit reference law, for verification and logging only."""
    ff = np.zeros(4) if feedforward is None else vec(feedforward)
    tau = np.asarray(profile.kp) * (sample.target - sample.q)
    tau += np.asarray(profile.kd) * (sample.target_velocity - sample.velocity) + ff
    return np.clip(tau, -np.asarray(profile.effort_limit), profile.effort_limit)
