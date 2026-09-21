"""Full dynamics and failure gates for the separate Hand 2 cutting demo."""
import mujoco
import numpy as np
import pytest

from robot_core.paths import asset_root
from twin_sim.wuji2_chopping import Wuji2ChoppingDemo

pytestmark = pytest.mark.skipif(not (asset_root()/'wuji-description/hand2').is_dir(),
                                reason='requires local Hand 2 assets')


@pytest.mark.parametrize('pip_guided', [False, True])
def test_nine_cuts_three_regrasps_and_hand_first_follow(pip_guided):
    demo = Wuji2ChoppingDemo(pip_guided=pip_guided)
    s, m, d = demo.hand, demo.model, demo.data
    assert m.nu == 34
    assert m.body('right_link1').id >= 0
    start = d.qpos.copy()
    held_steps = 0
    actual_cut_positions = []
    for _ in range(3000):
        before = d.ctrl[s.right.actuator_ids].copy()
        frozen = (demo.phase == 'WAIT_FOR_HAND' or
                  (demo.phase == 'HAND' and s.phase in ('PIP_ALIGN', 'RELEASE_MOVE', 'RESEAT', 'SETTLE')))
        phase = demo.phase
        r = demo.step()
        if frozen:
            np.testing.assert_array_equal(d.ctrl[s.right.actuator_ids], before)
            held_steps += 1
        if phase in ('CUT_DOWN', 'CUT_UP'):
            assert s.phase == 'SUPPORT_RETREAT'
            actual_cut_positions.append(d.geom_xpos[s.blade].copy())
        if demo.done:
            break
    assert r['success'], r
    assert r['cuts'] == 9 and r['knife_follows'] == 3
    assert s.completed == 3 and s.wrist_retreats == 9
    assert held_steps > 100
    assert np.ptp(np.array(actual_cut_positions)[:, 2]) > .02
    assert np.max(np.abs(d.qpos-start)) > .01
    assert demo.hold_time >= 2
    assert r['min_knife_hand_y_gap_mm'] > 2
    assert r['min_knife_food_z_gap_mm'] > 2
    assert r['peak_knife_contact_n'] == 0
    assert s.peak_helper_contact_n == s.peak_self_contact_n == 0
    assert not d.warning.number.any()
    follows = [e for e in demo.events if e['event'] == 'FOLLOW_HAND_START']
    assert [e['completed_regrasps'] for e in follows] == [1, 2, 3]
    assert [e['cuts'] for e in follows] == [3, 6, 9]
    if pip_guided:
        assert len(s.pip_support_events) == len(s.pip_gate_events) == 3
        assert np.min([e['pip_lead_mm'] for e in s.pip_support_events]) > 2
        assert np.max(np.abs([e['pip_lead_mm'] for e in s.pip_gate_events])) <= .5
        releases = [e['time'] for e in s.events if e['phase'] == 'RELEASE_MOVE']
        np.testing.assert_allclose(releases, [e['time_s'] for e in s.pip_gate_events])


def test_elapsed_time_does_not_bypass_pip_alignment(monkeypatch):
    from twin_sim.wuji2_pip_guidance import PipGuidedWuji2Plant
    s = PipGuidedWuji2Plant()
    s._phase('RELEASE_MOVE')
    assert s.phase == 'PIP_ALIGN'
    monkeypatch.setattr(s, 'middle_leads', lambda: np.full(3, .002))
    monkeypatch.setattr(s, 'loads', lambda: np.full(3, .45))
    monkeypatch.setattr(s, '_command', lambda dip: None)
    monkeypatch.setattr(s, '_integrate', lambda: None)
    for _ in range(110):
        s.step()
        if s.phase == 'FAULT':
            break
    assert s.phase == 'FAULT' and s.reason == 'pip_alignment_timeout'
    assert not s.pip_gate_events


def test_knife_preflight_is_atomic_and_rejects_food_penetration():
    demo = Wuji2ChoppingDemo()
    before = demo.data.qpos.copy(), demo.data.ctrl.copy()
    queue = np.array(demo.queue)
    target = demo._pose()
    target[2, 3] -= .2
    with pytest.raises(ValueError, match='preflight'):
        demo._plan(target, 2, 'UNSAFE')
    np.testing.assert_array_equal(demo.data.qpos, before[0])
    np.testing.assert_array_equal(demo.data.ctrl, before[1])
    np.testing.assert_array_equal(demo.queue, queue)


def test_missing_support_prevents_follow_and_times_out(monkeypatch):
    demo = Wuji2ChoppingDemo()
    demo.queue = []
    demo.phase = 'WAIT_FOR_HAND'
    demo.wait_start = demo.data.time
    target = demo.data.ctrl[demo.hand.right.actuator_ids].copy()
    monkeypatch.setattr(demo, '_support_valid', lambda: False)
    for _ in range(160):
        r = demo.step()
        np.testing.assert_array_equal(demo.data.ctrl[demo.hand.right.actuator_ids], target)
        if demo.done:
            break
    assert r['fault'] == 'hand_support_timeout'
    assert not r['success']
    assert not any(e['event'] == 'FOLLOW_HAND_START' for e in demo.events)


def test_missing_support_stops_an_active_stroke(monkeypatch):
    demo = Wuji2ChoppingDemo()
    demo.motion = demo.phase = 'CUT_DOWN'
    target = demo.data.ctrl[demo.hand.right.actuator_ids].copy()
    monkeypatch.setattr(demo, '_support_valid', lambda: False)
    r = demo.step()
    assert r['fault'] == 'support_lost_during_knife_motion'
    np.testing.assert_array_equal(demo.data.ctrl[demo.hand.right.actuator_ids], target)
    assert demo.done and not r['success']
