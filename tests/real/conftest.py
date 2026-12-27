"""Use plain values instead of the manufacturer's command constructor."""
from types import SimpleNamespace

import pytest


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    from cooking.real import resources
    monkeypatch.delenv('COOKING_OMI_HARDWARE', raising=False)
    monkeypatch.setitem(vars(resources.w), 'JointCommand',
                        lambda position, velocity, torque: SimpleNamespace(
                            position=position, velocity=velocity, torque=torque))
