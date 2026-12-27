"""Contact-driven, single-hand regrasp. The task has no food height input."""

from dataclasses import dataclass

import numpy as np

from .scene import HOME, TABLE

START = np.array([[0.412, -0.0019, 0.315], [0.434, -0.0066, 0.315], [0.456, 0.0018, 0.315]])
CURL = np.radians(23.0)
OPEN = np.radians(3.0)
BACK = np.array([0.0, 1.0, 0.0])


def smooth(x):
    return x * x * (3 - 2 * x)


@dataclass(frozen=True)
class FingerTransfer:
    """Optional left-hand lift profile. Shift limits use the original 150-step phase scale."""

    steps: int
    shift_start: float
    shift_end: float
    lift_mm: float
    landing_mm: float

    def __post_init__(self):
        if (
            type(self.steps) is not int
            or not 12 <= self.steps <= 23
            or not 0 <= self.shift_start < self.shift_end <= 150
            or not 50 <= self.shift_end - self.shift_start <= 80
            or not 8 <= self.lift_mm <= 13
            or not 0 <= self.landing_mm <= 2
        ):
            raise ValueError("Invalid left-hand transfer profile")


class Regrasp:
    def __init__(self, robot, *, home=HOME, retreat=0.014, stride=0.010, segments=1):
        if segments not in (1, 3) or not (0 < retreat <= 0.02 and 0 < stride <= 0.02):
            raise ValueError("Expected 1 or 3 segments and distances in (0, 20] mm")
        self.segments = segments
        self.r = r = robot
        self.retreat, self.stride = retreat, stride
        self.pos, self.rot = r.fk(home)
        self.arm, self.tips = home.copy(), START.copy()
        self.curl = CURL
        self.hand = r.fingers(home, r.d.qpos[r.hand.q], START, np.full(3, CURL))
        r.reset(self.arm, self.hand)
        self.loads = np.zeros(3)
        self.reseat_policy = None
        self.transfer_profile = None
        self.phase = "READY"

    def observe(self):
        """Controller observations exclude food geometry and simulator truth."""
        d, h = self.r.d, self.r.hand
        wrist = d.body("l_wrist")
        return {
            "phase": self.phase,
            "joint_position": d.qpos[h.q],
            "joint_velocity": d.qvel[h.v],
            "wrist_position_world": wrist.xpos.copy(),
            "wrist_quaternion_wxyz": wrist.xquat.copy(),
            "fingertip_position_world": d.site_xpos[self.r.tips],
            "fingertip_tactile_n": self.loads.copy(),
            "table_height_m": TABLE,
            "retreat_direction_world": BACK.copy(),
        }

    def plan(self):
        if self.tips[:, 2].min() < TABLE + 0.004:
            raise RuntimeError("Table boundary reached")
        r = self.r
        self.arm = r.ik(self.pos, self.rot, self.arm)
        self.hand = r.fingers(self.arm, self.hand, self.tips, np.full(3, self.curl))
        return self.arm, self.hand

    def tick(self, targets=None):
        arm, hand = self.plan() if targets is None else targets
        self.r.command(left=arm, hand=hand)
        self.loads = self.r.step()
        if self.reseat_policy is not None:
            self.reseat_policy.observe(self.loads)
        if self.phase in ("SUPPORT_RETREAT", "HOLD") and np.min(self.loads) < 0.08:
            raise RuntimeError("Lost support")
        if np.any(self.loads > 3):
            raise RuntimeError("Excess load")

    def regulate(self):
        self.tips[:, 2] += np.clip((self.loads - 0.55) * 0.00018, -0.00012, 0.00012)

    def settle(self, phase):
        self.phase = phase
        stable = 0
        for _ in range(240):
            self.regulate()
            self.tick()
            yield self.phase
            stable = stable + 1 if np.all((self.loads > 0.38) & (self.loads < 0.75)) else 0
            if phase == "RESEAT" and stable:
                self.phase = "SETTLE"
            if stable >= 20:
                return
        raise RuntimeError("Could not establish stable three-finger support")

    def run(self):
        """One request per cycle. A completed HOLD can accept the next request."""
        if self.phase not in ("READY", "HOLD"):
            raise RuntimeError("Reset required or cycle already running")
        try:
            if self.phase == "READY":
                yield from self.approach()
            yield from self.move()
        except (RuntimeError, ValueError, np.linalg.LinAlgError):
            self.phase = "FAULT"
            raise

    def approach(self):
        self.phase = "APPROACH"
        for _ in range(650):
            self.pos[2] -= 0.00011
            self.tips[:, 2] -= 0.00011
            self.tick()
            yield self.phase
            if self.loads.max() > 0.08:
                break
        else:
            raise RuntimeError("No food detected")
        yield from self.settle("ESTABLISH_SUPPORT")

    def hold_xy(self, anchor, gain=0.12):
        """Correct compliance without changing the target normal load."""
        error = anchor - self.r.d.site_xpos[self.r.tips, :2]
        self.tips[:, :2] += np.clip(gain * error, -0.00004, 0.00004)

    def prepare_liftoff(self, anchor):
        if np.max(np.abs(self.r.profile_angles())) > 6:
            raise RuntimeError("Finger alignment failed before liftoff")
        return ()

    def move(
        self,
        *,
        second_segment_extra=0.0,
        segment_steps=None,
        transfer_steps=150,
        hold_steps=100,
        loaded_retreat_steps=None,
    ):
        # Shift a fraction of the full retreat from the third segment to the
        # second while keeping the total wrist travel and final posture fixed.
        if not 0 <= second_segment_extra < 1 / 3 or (second_segment_extra and self.segments != 3):
            raise ValueError("Redistribution requires three forward segments")
        profile = self.transfer_profile
        if profile is not None:
            transfer_steps = profile.steps
        self.phase = "SUPPORT_RETREAT"
        start = self.pos.copy()
        anchor = self.r.d.site_xpos[self.r.tips, :2].copy()
        nominal = self.tips[:, :2].copy()
        if segment_steps is None:
            segment_steps = (240 // self.segments,) * self.segments
        if (
            len(segment_steps) != self.segments
            or min(segment_steps) < 1
            or transfer_steps < 1
            or hold_steps < 1
        ):
            raise ValueError("Invalid regrasp timing")
        active = loaded_retreat_steps
        if active is not None and (
            self.segments != 3 or type(active) is not int or not 1 <= active <= min(segment_steps[1:])
        ):
            raise ValueError("Loaded retreat must fit both inter-cut segments")
        for segment, steps in enumerate(segment_steps):
            # Only the two moves between cuts use the shorter wrist trajectory.
            # Keep regulating pressure at its endpoint until the next stroke.
            motion_steps = active if segment > 0 and active is not None else steps
            for i in range(1, steps + 1):
                local = smooth(min(i / motion_steps, 1.0))
                u = (segment + local) / self.segments
                if segment == 1:
                    u += second_segment_extra * local
                elif segment == 2:
                    u += second_segment_extra * (1 - local)
                self.pos = start + u * (self.retreat * BACK + [0, 0, 0.006])
                self.curl = CURL + (OPEN - CURL) * u
                self.hold_xy(anchor)
                self.regulate()
                self.tick()
                yield self.phase

        yield from self.prepare_liftoff(anchor)
        self.phase = "RELEASE_MOVE"
        # Check the entire unsupported path before releasing the potato.
        path = []
        origin = self.tips.copy()
        for index in range(1, transfer_steps + 1):
            i = index * 150 / transfer_steps
            if profile is None:
                u = smooth(i / 150)
                shift = smooth(np.clip((i - 40) / 70, 0, 1))
                lift = 0.011 * np.sin(np.pi * u) ** 2
            else:
                # Start lifting earlier, finish the horizontal shift before landing,
                # and let the learned reseating controller close the last gap.
                u = i / 150
                shift = smooth(
                    np.clip((i - profile.shift_start) / (profile.shift_end - profile.shift_start), 0, 1)
                )
                lift = (
                    profile.lift_mm * 0.001 * np.sin(np.pi * u) ** 2 + profile.landing_mm * 0.001 * shift
                )
            self.pos = start + (self.retreat + (self.stride - self.retreat) * shift) * BACK
            self.pos[2] += 0.006 * (1 - shift) + 0.007 * np.sin(np.pi * u) ** 2
            self.curl = OPEN + (CURL - OPEN) * shift
            self.tips = origin + self.stride * BACK * shift
            self.tips[:, :2] += (nominal - origin[:, :2]) * shift
            self.tips[:, 2] += lift
            path.append(self.plan())
        for i, targets in enumerate(path, 1):
            self.tick(targets)
            if 55 <= i * 150 / transfer_steps <= 95 and np.max(self.loads) > 0.05:
                raise RuntimeError("Fingers still loaded during transfer")
            yield self.phase
        if self.reseat_policy is not None:
            yield from self.reseat_policy.reseat(self, hold_steps)
            return
        yield from self.settle("RESEAT")
        self.phase = "HOLD"
        for _ in range(hold_steps):
            self.regulate()
            self.tick()
            yield self.phase
