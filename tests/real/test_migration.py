import json
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from cooking.real import resources, wuji_pair
from cooking.real.review import summarize


def test_offline_plan_has_no_native_dependencies(monkeypatch, capsys):
    def forbidden(*args):
        pytest.fail('unexpected hardware access')
    monkeypatch.setattr(wuji_pair, 'network_check', forbidden)
    monkeypatch.setattr(resources.HandSDK, '__getattr__', forbidden)
    wuji_pair.main('simulate')
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 4
    assert 'A Y 腕部累计 mm 20.0' in lines[1]
    assert 'B Y 腕部累计 mm 10.0' in lines[3]


def test_default_gate():
    with pytest.raises(SystemExit, match='默认离线'):
        resources.require_hardware()


def test_model_is_self_contained():
    for path in (resources.MODEL, resources.MODEL.with_name('right_with_mount.urdf')):
        root = ET.parse(path)
        assert len(root.findall("joint[@type='revolute']")) == 20
        for mesh in root.iter('mesh'):
            target = (path.parent / mesh.get('filename')).resolve()
            assert target.is_relative_to(resources.ESSENTIAL) and target.is_file()


def test_short_legacy_log(tmp_path):
    path = tmp_path/'pair-A.json'
    q = np.zeros(20).tolist()
    path.write_text(json.dumps(dict(mode='A', axis='-Z', samples=[
        [0, 0, 0, 0, q, q], [1, 0, .3, .5, q, q, None, 0, {}]])))
    row = summarize(path)
    assert row['step_mm'] is None and row['requested_steps'] is None
    assert row['max_tracking_error_mm'] == pytest.approx(.2)
