"""Regression boundaries for the native adapter; SDK runs use the raw-data checker."""
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from robot_core.paths import asset_root
from twin_sim.wuji2_chopping import Wuji2ChoppingDemo
from twin_sim.isaac_wuji2_chopping import PhysxWuji2Plant

pytestmark=pytest.mark.skipif(not (asset_root()/'wuji-description/hand2').is_dir(),
                             reason='requires local Hand 2 assets')


@pytest.fixture(scope='module')
def reset_state():
    reference=Wuji2ChoppingDemo()
    return {'qpos':reference.data.qpos.copy(),'qvel':reference.data.qvel.copy(),
            'ctrl':reference.data.ctrl.copy(),'palm':reference.hand.palm.copy(),
            'targets':reference.hand.targets.copy()}


def test_native_controller_reset_never_runs_mujoco_physics(reset_state,monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError('second physics integrator called')
    monkeypatch.setattr(mujoco,'mj_step',forbidden)
    plant=PhysxWuji2Plant(SimpleNamespace(finger_loads=np.zeros(3)),reset_state)
    assert plant.model.nu==34
    assert plant.phase=='READY'
    np.testing.assert_array_equal(plant.data.qpos,reset_state['qpos'])
    assert plant.model_metadata['physical_backend']=='Isaac Sim Kit native PhysX'


def test_new_support_keeps_pressure_command_without_moving_actual_state(reset_state,monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError('second physics integrator called')
    monkeypatch.setattr(mujoco,'mj_step',forbidden)
    plant=PhysxWuji2Plant(SimpleNamespace(finger_loads=np.full(3,.65)),reset_state)
    actual_q=plant.data.qpos.copy()
    actual_tips=np.array([plant.data.geom_xpos[f.tip].copy() for f in plant.fingers])
    plant.targets[:,2]=actual_tips[:,2]-.0003
    pressure=plant.targets[:,2].copy()
    plant._start_support()
    assert plant.phase=='SUPPORT_RETREAT'
    np.testing.assert_array_equal(plant.data.qpos,actual_q)
    np.testing.assert_allclose(plant.targets[:,:2],actual_tips[:,:2],atol=1e-12)
    np.testing.assert_array_equal(plant.targets[:,2],pressure)
