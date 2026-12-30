"""Check the diagnostic against the real software gate, without opening devices."""
import json
import pytest

from cooking.real.wuji_combo import LevelHold
from tools.real import level_practice as practice


def test_saved_angle_without_devices(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(practice, 'LinuxGamepad', lambda: pytest.fail('opened gamepad'))
    snapshot = practice.synthetic(13.656842)
    path = tmp_path / 'flange.json'
    path.write_text(json.dumps(snapshot, default=lambda a: a.tolist()))
    practice.compare_snapshot(path)
    output = capsys.readouterr().out
    assert '13.657°' in output and '25 秒超时' in output
    assert '40 秒内到达' in output
    assert not any(LevelHold().command(snapshot, 0.))
    with pytest.raises(RuntimeError, match='15.100° 超出 15°'):
        LevelHold().command(practice.synthetic(15.1), 0.)


@pytest.mark.parametrize('angle', [0., .24, 1., 7.99, 13.657, 14.99])
def test_estimate_matches_ideal_in_range(angle):
    hold = LevelHold()
    expected = practice.estimate_time(angle)
    for tick in range(400):
        step = hold.command(practice.synthetic(angle), tick / 10)
        if hold.done:
            assert tick / 10 == expected
            return
        angle -= step[5]
    pytest.fail('did not converge')


def test_direction_timeout_and_watchdog():
    with pytest.raises(RuntimeError, match='未朝上'):
        LevelHold().command(practice.synthetic(179.), 0.)
    for delay, reason in ((2.1, '无进展'), (40., '超时')):
        hold = LevelHold()
        hold.command(practice.synthetic(2.), 0.)
        with pytest.raises(RuntimeError, match=reason):
            hold.command(practice.synthetic(2.), delay)
