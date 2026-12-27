"""Position-only probe, command freezing, invalid-state handling and SDK mapping."""

from dataclasses import replace
from types import SimpleNamespace as NS
import time

import numpy as np
import pytest

from cooking.mit_contact import Calibration, Detector, Probe, Profile, Sample, mit_torque
from cooking.mit_contact_sdk import WujiV2Adapter, decode_sample


def calibration(p):
    return Calibration(p.signature, [0.] * 4, [0.] * 3, .012, .004, .001)


def sample(p, t, error=0., **kwargs):
    return Sample(t, -error * p.unit, np.zeros(4), np.zeros(4), np.zeros(4), **kwargs)


def test_position_error_requires_persistence_then_releases():
    p = Profile()
    d = Detector(p, calibration(p))
    for t in np.arange(0, .04, .005):
        result = d.update(sample(p, t))
    assert result["state"] == "FREE"
    assert d.update(sample(p, .04, .03))["state"] == "FREE"
    for t in np.arange(.045, .071, .005):
        result = d.update(sample(p, t, .03))
    assert result["state"] == "CONTACT"
    for t in np.arange(.075, .111, .005):
        result = d.update(sample(p, t))
    assert result["state"] == "FREE"


@pytest.mark.parametrize("condition", ["limited", "invalid", "gap", "error", "path", "speed"])
def test_unobservable_conditions_return_unknown_not_contact_or_release(condition):
    p = Profile()
    d = Detector(p, calibration(p))
    d.update(sample(p, 0))
    s = sample(p, .005)
    if condition == "limited": s.limited = True
    if condition == "invalid": s.valid = False
    if condition == "gap": s.time_s = .1
    if condition == "error": s.q[:] = -.3
    if condition == "path": s.target[1] = .02
    if condition == "speed": s.target_velocity = p.unit * .2
    result = d.update(s)
    assert result["state"] == "UNKNOWN" and result["reason"]


def test_free_motion_calibration_uses_targets_and_rejects_changed_gains():
    p = Profile()
    samples = []
    for i, progress in enumerate(np.linspace(0, p.travel_rad, 200)):
        target = progress * p.unit
        error = .003 + .02 * progress
        samples.append(Sample(i * .005, target - error * p.unit, p.speed_rad_s * p.unit,
                              target, p.speed_rad_s * p.unit))
    c = Calibration.fit(p, np.zeros(4), samples)
    assert c.free_error_p995_rad < 1e-5
    with pytest.raises(ValueError, match="mismatch"):
        Detector(replace(p, kp=(1.,) * 4), c)
    with pytest.raises(ValueError, match="cover"):
        Calibration.fit(p, np.zeros(4), samples[:100])


def test_hold_freezes_commanded_preload_and_release_retracts():
    p = Profile(settle_s=.01)
    controller = Probe(p, np.zeros(4))
    free = {"state": "FREE", "reason": None}
    contact = {"state": "CONTACT", "reason": None}
    for t in np.arange(0, .11, .01):
        target, _ = controller.step(t, free)
    held, v = controller.step(.11, contact)
    np.testing.assert_array_equal(target, held)
    for t in (i / 100 for i in range(12, 20)):
        q, v = controller.step(t, contact)
        np.testing.assert_array_equal(q, held)
        assert not v.any()
    q, v = controller.step(.20, free)
    assert controller.reason == "contact_released"
    assert q @ p.unit < held @ p.unit and v @ p.unit < 0


def test_mit_law_has_physical_units_velocity_term_and_total_output_limit():
    p = Profile()
    s = Sample(0, np.zeros(4), np.zeros(4), np.ones(4), np.ones(4))
    np.testing.assert_allclose(mit_torque(p, s), p.effort_limit)
    s.target = np.zeros(4)
    np.testing.assert_allclose(mit_torque(p, s), p.kd)


def test_mujoco_integrated_actuator_matches_mit_v2_reference_law():
    from cooking.mit_contact_bench import Bench
    p = Profile()
    bench = Bench(p)
    for distance in (.005, .02, .04):
        s, tau, force = bench.tick(bench.origin + distance * p.unit, .05 * p.unit)
        np.testing.assert_allclose(tau, mit_torque(p, s), atol=1e-10)
        assert force == 0


def test_replay_cannot_use_force_or_current_as_a_hidden_input():
    from cooking.mit_contact_bench import from_row
    p = Profile()
    first, second = Detector(p, calibration(p)), Detector(p, calibration(p))
    for i in range(30):
        s = sample(p, i * .005, .03 if i > 10 else 0)
        row = dict(time_s=s.time_s, q=s.q.tolist(), velocity=s.velocity.tolist(),
                   target=s.target.tolist(), target_velocity=s.target_velocity.tolist(),
                   torque_nm=[0.] * 4, reference_force_n=0.)
        a = first.update(from_row(row))
        row.update(torque_nm=[1e6] * 4, reference_force_n=1e6, current_a=[1e6] * 4)
        assert a == second.update(from_row(row))


class Resource:
    def __init__(self, value): self.value = value
    def get(self): return self.value
    def set(self, value): self.value = value


class Gains(Resource):
    def get(self): return [NS(kp=k, kd=d) for k, d in self.value]


class FakeHand:
    serial_number = "TEST-HAND-2.2"

    def __init__(self):
        self.mode = Resource("mit")
        self.limits = Resource([.1] * 20)
        self.gains = Gains([(0., 0.)] * 20)
        self.words = [NS(ext_state=1) for _ in range(20)]
        self.frames, self.disables, self.closed = [], 0, False

    def disable(self):
        self.disables += 1
        for w in self.words: w.ext_state = 1

    def firmware_version(self): return Resource("v3.3.0")
    def online_joints_count(self): return Resource(20)
    def control_mode(self): return self.mode
    def effort_limit(self): return self.limits
    def mit_params(self): return self.gains
    def current_scale(self): return Resource([None] * 20)
    def set_constant(self, *args, **kwargs): pass
    def set_position_table(self, *args, **kwargs): pass
    def joint_command(self): return NS(publish=lambda: self)
    def send(self, frame): self.frames.append(frame)
    def close(self): self.closed = True
    def joint(self, i): return NS(status_word=lambda: Resource(self.words[i]))
    def enable(self, joints):
        for i, flag in enumerate(joints):
            if flag: self.words[i].ext_state = 2


def nid_index(nid):
    if nid < 1 or nid > 24 or nid % 5 == 0:
        raise ValueError("Invalid nid")
    return (nid - 1) // 5 * 4 + (nid - 1) % 5


SDK = NS(ControlMode=NS(MitV2="mit_v2"), FeedForwardMode=NS(Off=0),
         JointCommand=lambda q, v, tau: NS(position=q, velocity=v, effort=tau),
         WujiHand2=NS(nid_to_joint_index=nid_index))


def adapter():
    p = Profile(simulation_only=False, serial_number=FakeHand.serial_number, fixture_id="fixture-A")
    h = FakeHand()
    return WujiV2Adapter(h, SDK, p, [(-1., 1.)] * 4), h


def test_hardware_adapter_is_inert_by_default():
    link, h = adapter()
    with pytest.raises(RuntimeError, match="authorization"):
        link.configure(np.zeros(20))
    assert h.disables == 0 and not h.frames
    with pytest.raises(RuntimeError):
        link.enable_selected(np.zeros(20), feedback_received_s=time.monotonic())


def test_sdk_only_enables_selected_finger_and_preserves_other_joint_targets():
    link, h = adapter()
    q = np.full(20, .1)
    link.configure(q, allow_configuration=True)
    assert all(w.ext_state == 1 for w in h.words)
    link.enable_selected(q, feedback_received_s=time.monotonic(), allow_motion=True)
    assert [i for i,w in enumerate(h.words) if w.ext_state == 2] == [4, 5, 6, 7]
    assert len(h.frames[-1]) == 20
    np.testing.assert_array_equal([x.position for x in h.frames[-1]], q)
    assert all(x.effort == 0 for x in h.frames[-1])
    link.close()
    assert h.closed and all(w.ext_state == 1 for w in h.words)


def test_clamped_effort_limit_aborts_configuration_and_disables():
    link, h = adapter()
    original = h.limits.set
    h.limits.set = lambda x: original([min(v, .03) for v in x])
    with pytest.raises(RuntimeError, match="clipped"):
        link.configure(np.zeros(20), allow_configuration=True)
    assert not link.prepared and h.disables >= 2


def test_stale_feedback_stops_active_adapter():
    link, h = adapter()
    q = np.zeros(20)
    link.configure(q, allow_configuration=True)
    link.enable_selected(q, feedback_received_s=time.monotonic(), allow_motion=True)
    with pytest.raises(RuntimeError, match="Stale"):
        link.send(np.zeros(4), np.zeros(4), feedback_received_s=time.monotonic() - 1)
    assert not link.active and h.closed


def test_decoder_uses_nid_mapping_and_rejects_missing_or_future_data():
    p = Profile()
    entries = [NS(nid=n, position=n / 100, velocity=0.) for n in (9, 7, 6, 8)]
    words = NS(ext_state=2, position_limit_active=False, velocity_limit_active=False, current_limit_active=False)
    diagnostics = [NS(nid=n, status_word=words, error_code_current=0) for n in (6, 7, 8, 9)]
    frame = NS(header=NS(timestamp_us=1000000), joints=entries)
    kwargs = dict(command_device_time_s=.99, diagnostic_entries=diagnostics,
                  diagnostics_device_time_s=1., received_s=10., now_s=10.001)
    s = decode_sample(frame, SDK, p, np.zeros(4), np.zeros(4), **kwargs)
    np.testing.assert_allclose(s.q, [.06, .07, .08, .09])
    with pytest.raises(ValueError, match="newer"):
        decode_sample(frame, SDK, p, np.zeros(4), np.zeros(4), **{**kwargs, "command_device_time_s": 1.01})
    frame.joints = entries[:3]
    with pytest.raises(ValueError, match="Missing"):
        decode_sample(frame, SDK, p, np.zeros(4), np.zeros(4), **kwargs)
