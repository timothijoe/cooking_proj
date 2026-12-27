"""MIT_V2 tracking with bounded integral feedforward and latched obstruction stop.

No simulator, scene label, external-force measurement or measured motor torque
is an input. A known-free calibration is necessary; indistinguishable internal
loads and external contact remain an observability limit.
"""

from dataclasses import asdict, dataclass

import numpy as np

from .mit_contact import Profile, Sample, basis, vec


@dataclass(frozen=True)
class TrackingSettings:
    ki: float = .6  # Nm / (rad s)
    integral_limit_nm: float = .02
    integral_slew_nm_s: float = .008
    goal_tolerance_rad: float = .003
    goal_velocity_rad_s: float = .02
    goal_dwell_s: float = .2
    timeout_s: float = 8.

    def __post_init__(self):
        if any(not np.isfinite(x) or x <= 0 for x in asdict(self).values()):
            raise ValueError("Tracking settings must be positive and finite")


@dataclass
class FreeTrackingModel:
    profile_signature: str
    origin: list
    coefficients: list
    on_rad: float
    off_rad: float
    residual_p995_rad: float

    @classmethod
    def fit(cls, profile, origin, samples):
        if len(samples) < 100 or any(not s.valid or s.limited for s in samples):
            raise ValueError("Need a complete, valid, unsaturated known-free calibration")
        origin = vec(origin)
        for sample in samples:
            vec(sample.q)
            vec(sample.velocity)
        x = np.array([basis(profile, origin, s) for s in samples])
        if np.ptp(x[:, 1]) < .8 * profile.travel_rad:
            raise ValueError("Calibration must cover the full intended travel")
        y = np.array([s.target - s.q for s in samples])
        coef = np.linalg.solve(x.T @ x + np.eye(3) * 1e-6, x.T @ y)
        residual = (y - x @ coef) @ profile.unit
        bound = float(np.quantile(np.abs(residual), .995))
        if max(.012, bound + .008) >= .7 * profile.error_abort_rad:
            raise ValueError("Free tracking uncertainty is too large for contact discrimination")
        return cls(profile.signature, origin.tolist(), coef.tolist(), max(.012, bound + .008),
                   max(.004, bound + .002), bound)

    def expected_error(self, profile, sample):
        return basis(profile, np.array(self.origin), sample) @ np.asarray(self.coefficients)


class TrackingController:
    """The exact same controller is used for free and obstructed trials.

    Suspicion pauses reference progress and integration immediately. Confirmed
    obstruction latches the commanded pose and existing compensation. Removal
    of the obstacle does not automatically resume a stopped trial.
    """

    def __init__(self, profile: Profile, model: FreeTrackingModel, settings=None, *, compensate=True):
        if profile.signature != model.profile_signature:
            raise ValueError("Calibration/profile mismatch")
        self.p, self.model, self.settings = profile, model, settings or TrackingSettings()
        if self.settings.integral_limit_nm >= min(profile.effort_limit):
            raise ValueError("Integral limit must leave room for PD torque")
        self.compensate = compensate
        self.origin = vec(model.origin).copy()
        self.original_goal = self.origin + profile.travel_rad * profile.unit
        self.target, self.velocity = self.origin.copy(), np.zeros(4)
        self.feedforward = np.zeros(4)
        self.stage, self.reason = "SETTLE", None
        self.start = self.last = self.pending_since = self.goal_since = None
        self.contact_time = self.completed_time = None
        self.distance = 0.

    def update(self, sample: Sample, applied_feedforward):
        p, cfg = self.p, self.settings
        ff = vec(applied_feedforward)
        for a in (sample.q, sample.velocity, sample.target, sample.target_velocity):
            vec(a)
        now = float(sample.time_s)
        if not np.isfinite(now):
            raise ValueError("Invalid timestamp")
        first_sample = self.start is None
        if first_sample:
            self.start = self.last = now
        dt, elapsed = now - self.last, now - self.start
        self.last = now
        # Account for commanded feedforward. Otherwise reducing position error
        # through extra torque could hide an obstruction from the detector.
        equivalent_error = sample.target - sample.q + ff / np.asarray(p.kp)
        residual = float((equivalent_error - self.model.expected_error(p, sample)) @ p.unit)
        goal_error = float(np.max(np.abs(self.original_goal - sample.q)))
        bad = None
        if not sample.valid: bad = "invalid_feedback"
        elif sample.limited: bad = "output_limit"
        elif (not first_sample and dt <= 0) or dt > p.max_gap_s: bad = "sample_gap"
        elif np.max(np.abs(sample.target - sample.q)) > p.error_abort_rad: bad = "excess_error"
        progress = float((sample.target - self.origin) @ p.unit)
        if not -.005 <= progress <= p.travel_rad + .005:
            bad = "outside_calibrated_travel"
        elif np.linalg.norm(sample.target - self.origin - progress * p.unit) > .005:
            bad = "outside_calibrated_path"
        elif np.linalg.norm(sample.target_velocity) > p.speed_rad_s * 1.01:
            bad = "outside_calibrated_speed"
        elif np.max(np.abs(ff)) > cfg.integral_limit_nm + 1e-9:
            bad = "unexpected_feedforward"
        if bad:
            self.stage, self.reason = "FAULT", bad
            self.velocity[:] = 0.
        if self.stage in ("BLOCKED", "COMPLETE", "FAULT", "INCOMPLETE"):
            return self.observation(residual, goal_error)
        if elapsed >= cfg.timeout_s:
            self.stage, self.reason = "INCOMPLETE", "tracking_timeout"
            self.velocity[:] = 0.
            return self.observation(residual, goal_error)
        if self.stage == "SETTLE":
            if elapsed < p.settle_s:
                return self.observation(residual, goal_error)
            self.stage = "TRACK"
        if residual >= self.model.on_rad or (self.pending_since is not None and residual > self.model.off_rad):
            if self.pending_since is None:
                self.pending_since = now
            self.velocity[:] = 0.
            self.stage = "SUSPECT"
            if now - self.pending_since >= p.on_s - 1e-9:
                self.stage, self.reason, self.contact_time = "BLOCKED", "obstruction", now
            return self.observation(residual, goal_error)
        self.pending_since = None
        self.stage = "TRACK" if self.distance < p.travel_rad else "FINISH"
        if self.compensate and dt > 0:
            error = sample.target - sample.q
            delta = np.clip(cfg.ki * error * dt, -cfg.integral_slew_nm_s * dt, cfg.integral_slew_nm_s * dt)
            proposed = np.clip(self.feedforward + delta, -cfg.integral_limit_nm, cfg.integral_limit_nm)
            predicted_torque = np.asarray(p.kp) * error + np.asarray(p.kd) * (sample.target_velocity - sample.velocity) + proposed
            saturated = np.abs(predicted_torque) >= np.asarray(p.effort_limit) * .95
            # Conditional integration: do not accumulate in a saturated direction.
            pushing = proposed * error > self.feedforward * error
            self.feedforward = np.where(saturated & pushing, self.feedforward, proposed)
        old = self.distance
        self.distance = min(p.travel_rad, self.distance + p.speed_rad_s * dt)
        self.target = self.origin + self.distance * p.unit
        self.velocity = (self.distance - old) / dt * p.unit if dt > 0 else np.zeros(4)
        reached = (self.distance >= p.travel_rad and goal_error <= cfg.goal_tolerance_rad
                   and np.max(np.abs(sample.velocity)) <= cfg.goal_velocity_rad_s)
        self.goal_since = (now if self.goal_since is None else self.goal_since) if reached else None
        if self.goal_since is not None and now - self.goal_since >= cfg.goal_dwell_s - 1e-9:
            self.stage, self.reason, self.completed_time = "COMPLETE", "original_goal_reached", now
            self.velocity[:] = 0.
        return self.observation(residual, goal_error)

    def observation(self, residual, goal_error):
        return {"stage": self.stage, "reason": self.reason, "residual_rad": residual,
                "original_goal_error_rad": goal_error, "progress_rad": self.distance}
