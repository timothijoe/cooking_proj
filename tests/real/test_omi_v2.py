import json

import numpy as np
import pytest

from cooking.real import review, wrist_level, wuji_cycle, wuji_pair
from cooking.real.resources import RECORDINGS
from cooking.sim2real.omi_v2 import BASE, compare_arm


@pytest.mark.parametrize('entry', [wuji_cycle.check_live, wrist_level.read_feedback,
                                   wuji_pair.network_check, lambda: wuji_pair.main('combo')])
def test_offline_gate(entry):
    with pytest.raises(SystemExit, match='默认离线'):
        entry()


def test_idle_jog(tmp_path):
    path = tmp_path/'pair-J.json'
    q = [0.] * 20
    path.write_text(json.dumps(dict(mode='jog', axis='-Z',
                                    samples=[[0, None, 0, 0, q, q], [1, 307, 0, 0, q, q]])))
    row = review.summarize(path)
    assert row['last_button'] == 307 and row['last_stage'] is None


def test_archived_feedback():
    snapshot = BASE/'workspace_snapshot.json'
    if not snapshot.exists():
        pytest.skip('OMI V2 baseline unavailable')
    logs = sorted(RECORDINGS.glob('pair-J-179838*.json'))
    result = compare_arm(snapshot, logs)
    np.testing.assert_allclose(result['snapshot_offset_mm'], [0, 0, 16.5], atol=.005)
    assert result['rotation_deg'] < .002
    assert result['jac_linear_max'] < 3e-6
    assert result['jac_angular_max'] < 2e-5
    if result['frames']:
        assert result['raw_and_adjusted_max_mm'][1] < .005
