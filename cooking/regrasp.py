"""Contact-driven, single-hand regrasp. The task has no food height input."""

import numpy as np

from .scene import HOME, TABLE

START = np.array([[0.412, -0.0019, 0.315], [0.434, -0.0066, 0.315], [0.456, 0.0018, 0.315]])
CURL = np.radians(23.0)
OPEN = np.radians(3.0)
BACK = np.array([0.0, 1.0, 0.0])


def smooth(x):
    return x * x * (3 - 2 * x)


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

    def move(self):
        self.phase = "SUPPORT_RETREAT"
        start = self.pos.copy()
        anchor = self.r.d.site_xpos[self.r.tips, :2].copy()
        nominal = self.tips[:, :2].copy()
        for i in range(1, 241):
            segment, local = divmod((i - 1) * self.segments, 240)
            u = (segment + smooth((local + self.segments) / 240)) / self.segments
            self.pos = start + u * (self.retreat * BACK + [0, 0, 0.006])
            self.curl = CURL + (OPEN - CURL) * u
            # Compensate horizontal compliance while regulating normal load separately.
            error = anchor - self.r.d.site_xpos[self.r.tips, :2]
            self.tips[:, :2] += np.clip(0.12 * error, -0.00004, 0.00004)
            self.regulate()
            self.tick()
            yield self.phase

        if np.max(np.abs(self.r.profile_angles())) > 6:
            raise RuntimeError("Finger alignment failed before liftoff")
        self.phase = "RELEASE_MOVE"
        # Check the entire unsupported path before releasing the potato.
        path = []
        origin = self.tips.copy()
        for i in range(1, 151):
            u = smooth(i / 150)
            shift = smooth(np.clip((i - 40) / 70, 0, 1))
            self.pos = start + (self.retreat + (self.stride - self.retreat) * shift) * BACK
            self.pos[2] += 0.006 * (1 - shift) + 0.007 * np.sin(np.pi * u) ** 2
            self.curl = OPEN + (CURL - OPEN) * shift
            self.tips = origin + self.stride * BACK * shift
            self.tips[:, :2] += (nominal - origin[:, :2]) * shift
            self.tips[:, 2] += 0.011 * np.sin(np.pi * u) ** 2
            path.append(self.plan())
        for i, targets in enumerate(path, 1):
            self.tick(targets)
            if 55 <= i <= 95 and np.max(self.loads) > 0.05:
                raise RuntimeError("Fingers still loaded during transfer")
            yield self.phase
        yield from self.settle("RESEAT")
        self.phase = "HOLD"
        for _ in range(100):
            self.regulate()
            self.tick()
            yield self.phase
