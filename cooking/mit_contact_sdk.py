"""Explicit, injectable WUJI Hand 2.2 MIT_V2 bench adapter.

Importing this module does not import the SDK, discover, connect or enable a
device. A site-specific runner supplies a connected hand and clock-aligned
frames. The adapter is exercised with fakes, not certified on hardware.
"""

import time
import re

import numpy as np

from .mit_contact import FINGER_INDICES, Sample, vec


def indexed(entries, sdk):
    result = {}
    for entry in entries:
        index = int(sdk.WujiHand2.nid_to_joint_index(entry.nid))
        if index in result or not 0 <= index < 20:
            raise ValueError("Duplicate or invalid joint ID")
        result[index] = entry
    return result


def decode_sample(frame, sdk, profile, target, target_velocity, *, command_device_time_s,
                  diagnostic_entries, diagnostics_device_time_s, received_s, now_s):
    """Pair a device-clock state with an explicitly aligned command and diagnostics.

    Never silently pair an old state with the newest command. The external
    runner must select the command effective at frame.header.timestamp_us.
    Torque is intentionally not passed to the detector.
    """
    when = frame.header.timestamp_us * 1e-6
    if command_device_time_s > when or not np.isfinite(command_device_time_s):
        raise ValueError("Command is newer than the measured device state")
    if not 0 <= now_s - received_s <= profile.max_gap_s:
        raise ValueError("Stale host reception")
    if not 0 <= when - diagnostics_device_time_s <= profile.max_gap_s:
        raise ValueError("Stale or future diagnostics")
    states, diagnostics = indexed(frame.joints, sdk), indexed(diagnostic_entries, sdk)
    ids = FINGER_INDICES[profile.finger]
    if not all(i in states and i in diagnostics for i in ids):
        raise ValueError("Missing selected joint feedback")
    q = vec([states[i].position for i in ids])
    v = vec([states[i].velocity for i in ids])
    words = [diagnostics[i].status_word for i in ids]
    valid = all(w.ext_state == 2 for w in words) and all(diagnostics[i].error_code_current == 0 for i in ids)
    limited = any(w.position_limit_active or w.velocity_limit_active or w.current_limit_active for w in words)
    return Sample(when, q, v, vec(target), vec(target_velocity), valid, limited)


class WujiV2Adapter:
    def __init__(self, hand, sdk, profile, joint_bounds_rad):
        self.hand, self.sdk, self.profile = hand, sdk, profile
        self.ids = np.array(FINGER_INDICES[profile.finger])
        self.bounds = np.asarray(joint_bounds_rad, float)
        if self.bounds.shape != (4, 2) or not np.isfinite(self.bounds).all() or np.any(self.bounds[:, 0] >= self.bounds[:, 1]):
            raise ValueError("Provide verified application joint bounds, shape (4,2)")
        self.publisher = None
        self.prepared = self.active = False
        self.last_send = None
        self.last_target = None

    def configure(self, measured_q20, *, allow_configuration=False):
        p, h = self.profile, self.hand
        if not allow_configuration or p.simulation_only or not p.serial_number:
            raise RuntimeError("Explicit hardware profile and configuration authorization required")
        if h.serial_number != p.serial_number:
            raise ValueError("Device serial does not match profile")
        q = vec(measured_q20, 20)
        if np.any(q[self.ids] < self.bounds[:, 0]) or np.any(q[self.ids] > self.bounds[:, 1]):
            raise ValueError("Starting pose outside application bounds")
        end = q[self.ids] + p.travel_rad * p.unit
        if np.any(end < self.bounds[:, 0]) or np.any(end > self.bounds[:, 1]):
            raise ValueError("Planned probe exceeds application bounds")
        self.origin = q[self.ids].copy()
        self.base = q.copy()
        try:
            h.disable()
            version = tuple(map(int, re.findall(r"\d+", h.firmware_version().get())[:3]))
            if len(version) != 3 or version < (3, 1, 1):
                raise RuntimeError("Hand 2.2 requires firmware >= 3.1.1 for MIT_V2")
            if h.online_joints_count().get() != 20:
                raise RuntimeError("All 20 joints must be online before configuration")
            h.control_mode().set(self.sdk.ControlMode.MitV2)
            if h.control_mode().get() != self.sdk.ControlMode.MitV2:
                raise RuntimeError("MIT_V2 mode readback mismatch")
            limits = h.effort_limit().get()
            if len(limits) != 20 or any(x is None for x in limits):
                raise RuntimeError("Incomplete effort-limit readback")
            limits = vec(limits, 20).tolist()
            gains = [(0., 0.)] * 20
            for k, i in enumerate(self.ids):
                limits[i], gains[i] = p.effort_limit[k], (p.kp[k], p.kd[k])
            h.effort_limit().set(limits)
            h.mit_params().set(gains)
            applied_limits, applied_gains = h.effort_limit().get(), h.mit_params().get()
            if len(applied_limits) != 20 or len(applied_gains) != 20:
                raise RuntimeError("Incomplete settings readback")
            if any(x is None for x in applied_limits) or any(x is None for x in applied_gains):
                raise RuntimeError("Offline joint during settings readback")
            if not np.allclose(applied_limits, limits, rtol=1e-4, atol=1e-6):
                raise RuntimeError("Effort limits were clipped or differ from requested values")
            if not np.allclose([[g.kp, g.kd] for g in applied_gains], gains, rtol=1e-4, atol=1e-6):
                raise RuntimeError("MIT gains readback mismatch")
            if version >= (3, 2, 0):
                scales = h.current_scale().get()
                if len(scales) != 20 or any(scales[i] is not None and not np.isclose(scales[i], 1.) for i in self.ids):
                    raise RuntimeError("Unexpected persistent current scaling; inspect before testing")
            mask = [int(i in self.ids) for i in range(20)]
            h.set_constant(self.sdk.FeedForwardMode.Off, joints=mask)
            h.set_position_table(False, joints=mask)
            self.publisher = h.joint_command().publish()
            self.prepared = True
        except Exception:
            self.close()
            raise

    def enable_selected(self, measured_q20, *, feedback_received_s, allow_motion=False):
        if not allow_motion or not self.prepared:
            raise RuntimeError("Explicit motion authorization and configuration required")
        mask = [int(i in self.ids) for i in range(20)]
        try:
            current = vec(measured_q20, 20)
            if not 0 <= time.monotonic() - feedback_received_s <= self.profile.max_gap_s:
                raise RuntimeError("Fresh measured pose required before enabling")
            if np.max(np.abs(current[self.ids] - self.origin)) > .005:
                raise RuntimeError("Starting pose changed while disabled; reconfigure and recalibrate")
            self.base = current.copy()
            self.origin = current[self.ids].copy()
            end = self.origin + self.profile.travel_rad * self.profile.unit
            if np.any(end < self.bounds[:, 0]) or np.any(end > self.bounds[:, 1]):
                raise RuntimeError("Fresh starting pose invalidates planned travel bounds")
            self.hand.enable(joints=mask)
            hold = [self.sdk.JointCommand(float(q), 0., 0.) for q in self.base]
            self.publisher.send(hold)
            deadline = time.monotonic() + 2.
            while True:
                words = [self.hand.joint(i).status_word().get() for i in range(20)]
                if any(words[i].ext_state == 2 for i in range(20) if i not in self.ids):
                    raise RuntimeError("A nonselected joint is unexpectedly enabled")
                if all(words[i].ext_state == 2 for i in self.ids):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError("Selected joints did not enable")
                self.publisher.send(hold)
                time.sleep(.01)
            self.active = True
            self.last_target = self.origin.copy()
            self.last_send = time.monotonic()
            # Freshness must be checked by the next control-loop iteration;
            # do not relabel an old sensor sample with the current host time.
        except Exception:
            self.close()
            raise

    def send(self, target, velocity, *, feedback_received_s):
        if not self.active:
            raise RuntimeError("Adapter is not active")
        p, now = self.profile, time.monotonic()
        try:
            q, v = vec(target), vec(velocity)
            dt = now - self.last_send
            if not 0 <= now - feedback_received_s <= p.max_gap_s or not 0 <= dt <= p.max_gap_s:
                raise RuntimeError("Stale feedback or command loop")
            if np.any(q < self.bounds[:, 0]) or np.any(q > self.bounds[:, 1]):
                raise ValueError("Command exceeds application bounds")
            if np.max(np.abs(q - self.last_target)) > p.speed_rad_s * max(dt, .001) + 1e-5:
                raise ValueError("Position target slew exceeded")
            if np.max(np.abs(v)) > p.speed_rad_s + 1e-6:
                raise ValueError("Command velocity exceeded")
            frame = self.base.copy()
            frame[self.ids] = q
            velocities = np.zeros(20)
            velocities[self.ids] = v
            commands = [self.sdk.JointCommand(float(a), float(b), 0.) for a, b in zip(frame, velocities)]
            self.publisher.send(commands)
            self.last_target, self.last_send = q.copy(), now
            return now
        except Exception:
            self.close()
            raise

    def watchdog(self, feedback_received_s):
        """The runner must call independently; a stopped Python process cannot self-stop."""
        if self.active and (time.monotonic() - feedback_received_s > self.profile.max_gap_s
                            or time.monotonic() - self.last_send > self.profile.max_gap_s):
            self.close()
            raise RuntimeError("Bench watchdog timeout")

    def close(self):
        self.active = self.prepared = False
        try:
            self.hand.disable()
        finally:
            if self.publisher is not None:
                self.publisher.close()
                self.publisher = None
