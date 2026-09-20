import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from robot_core.paths import asset_root
from twin_sim import wuji2


pytestmark = pytest.mark.skipif(
    not (asset_root() / "wuji-description/hand2").is_dir(),
    reason="official Wuji Hand 2 assets must be restored under local/assets",
)


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("revision", ["beta1", "beta2"])
@pytest.mark.parametrize("with_mount", [False, True])
def test_official_urdf_mjcf_contract_and_dynamics(side, revision, with_mount):
    sim = wuji2.Wuji2Simulation(side, revision, with_mount=with_mount)
    urdf_path = wuji2.model_path(side, revision, with_mount=with_mount, format="urdf")
    urdf = ET.parse(urdf_path).getroot()
    joints = {j.get("name"): j for j in urdf.findall("joint") if j.get("type") == "revolute"}
    assert set(joints) == set(sim.names)
    assert sim.model.nq == sim.model.nv == sim.model.nu == 20
    for name, index in zip(sim.names, sim.joint_ids):
        joint = joints[name]
        limit = joint.find("limit")
        np.testing.assert_allclose(sim.model.jnt_range[index],
                                   [float(limit.get("lower")), float(limit.get("upper"))])
        np.testing.assert_allclose(sim.model.jnt_axis[index],
                                   np.fromstring(joint.find("axis").get("xyz"), sep=" "))
    for mesh in urdf.findall(".//mesh"):
        assert (urdf_path.parent / mesh.get("filename")).is_file()
    initial = sim.observation()["fingertip_position_m"]
    for _ in range(50):
        sim.command(wuji2.demo_target(sim.data.time))
        sim.step()
    obs = sim.observation()
    assert sim.data.time == pytest.approx(1.)
    assert np.isfinite(obs["position_rad"]).all()
    assert np.max(np.linalg.norm(obs["fingertip_position_m"] - initial, axis=1)) > .005
    assert not sim.data.warning.number.any()
    assert np.max(np.abs(obs["position_rad"] - obs["target_rad"])) < .15
    assert len(sim.pad_geom_ids) == (5 if revision == "beta2" else 0)
    if revision == "beta1":
        with pytest.raises(NotImplementedError):
            sim.fingertip_loads_n()


def test_invalid_commands_do_not_change_targets_or_advance_time():
    sim = wuji2.Wuji2Simulation()
    for invalid in (np.zeros((5, 4)), np.full(20, np.nan), np.full(20, 9.)):
        before = sim.data.ctrl.copy()
        with pytest.raises(ValueError):
            sim.command(invalid)
        np.testing.assert_array_equal(sim.data.ctrl, before)
    for duration in (0., -1., .003, float("nan")):
        with pytest.raises(ValueError):
            sim.step(duration)
        assert sim.data.time == 0


def test_sensor_pad_reports_real_mujoco_contact(monkeypatch):
    baseline = wuji2.Wuji2Simulation()
    np.testing.assert_array_equal(baseline.fingertip_loads_n(), np.zeros(5))
    # Deliberate static overlap only for this contact-reading unit test.
    center = baseline.data.geom_xpos[baseline.pad_geom_ids[1]]
    root = ET.fromstring(wuji2.scene_xml())
    ET.SubElement(root.find("worldbody"), "geom", name="test_probe", type="sphere",
                  size=".004", pos=" ".join(map(str, center)))
    monkeypatch.setattr(wuji2, "scene_xml", lambda *a, **kw: ET.tostring(root, encoding="unicode"))
    sim = wuji2.Wuji2Simulation()
    sim.step()
    assert sim.data.ncon > 0
    loads = sim.fingertip_loads_n()
    assert loads[1] > 0
    assert np.isfinite(loads).all()
    assert np.count_nonzero(loads) == 1
