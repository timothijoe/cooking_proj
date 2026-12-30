"""OMI V3 integration tests. All inputs are local files or simulated state."""
import json
import subprocess
import time
from types import SimpleNamespace

import numpy as np
import pytest

from cooking.assets import PROJECT
from cooking.real import wuji_cycle, xbox_hand_step
from cooking.real.gamepad_control import Mapping
from cooking.real.xbox_step import StepSelector
from cooking.real.resources import POSE
from cooking.sim2real import omi_v3 as sim
from cooking.sponge import INTERPRETER
from .offline_receiver import receiver


@pytest.mark.parametrize('duration', [None, 3.0])
def test_mismatched_receiver_rejected(duration):
    session = xbox_hand_step.HandSession(True, cycle=True)
    session.feedback = time.monotonic(), dict(walk_seconds=duration, walk_v2=True, control_armed=True)
    pad = SimpleNamespace(buttons={xbox_hand_step.RB: True}, axes={}, button_events=[])
    with pytest.raises(RuntimeError, match='接收端'):
        session.tick(StepSelector(), pad, Mapping(), True)
    assert session.stop.is_set() and session.worker is None


@pytest.mark.parametrize('prepared', [False, True])
def test_offline_xy(prepared):
    assert receiver.WALK_SECONDS == wuji_cycle.WALK_SECONDS == 2.35
    assert sim.TICKS == 650
    q = sim.fixture(prepared)
    wrist, hand = sim.references(q)
    assert wrist.shape == (2601, 3)
    assert np.max(abs(np.diff(hand, axis=0))) <= .00150001
    np.testing.assert_allclose(hand[::1300], np.tile(q, (3, 1)), atol=1e-12)
    np.testing.assert_allclose(wrist[::650, 1], -.0025*np.arange(5), atol=1e-12)
    np.testing.assert_allclose(wrist[141], [0, 0, .001625], atol=1e-12)
    np.testing.assert_allclose(wrist[470:651], np.tile([0, -.0025, 0], (181, 1)), atol=1e-12)


@pytest.mark.skipif(not INTERPRETER.exists() or not POSE.exists(), reason='requires sponge runtime and pose')
def test_contact_cycle(tmp_path):
    out = tmp_path/'level'
    subprocess.run([INTERPRETER, '-E', '-s', '-m', 'cooking.sponge.omi_cycle', out,
                    '--prepared', '--rounds', '1'], check=True, cwd=PROJECT)
    report = json.loads((out/'report.json').read_text())
    assert report['unexpected'] == [] and report['min_volume_ratio'] > 0
    assert min(report['start_load_N'][:3]) > .08
    x, y = report['steps']
    # The original air routine loses some support in contact. Keep it visible.
    assert 0 < x['support_min_N'] < .08 < y['support_min_N']
    for step in (x, y):
        assert step['moving_clear_max_N'] < .01
        np.testing.assert_allclose(step['lift_mm'], 8, atol=.5)
        np.testing.assert_allclose(step['travel_mm'], 5, atol=.3)
