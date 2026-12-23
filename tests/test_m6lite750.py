"""End-to-end check of the optional mixed-hand assembly and its native meshes."""

import mujoco as mj
import numpy as np

from cooking.cutting.setup750 import Slicer750


def test_gloved_support_and_steel_slicing():
    robot = Slicer750()
    m = robot.m
    assert m.nu == 54
    assert m.body("l_middle_finger_middle_cover").id > 0
    assert m.geom("shield").dataid[0] == m.mesh("guard").id
    assert m.geom("blade").dataid[0] == m.mesh("steel_hull").id
    assert m.geom("blade").type[0] == mj.mjtGeom.mjGEOM_MESH
    assert m.body("right_palm_link").id > 0
    assert robot.d.site("edge").xpos[2] > 0.30
    for phase in robot.run(1):
        assert robot.clearance() > 0.002
        assert min(robot.elbow_offsets()) >= 0.04
        assert robot.d.body("Link4_R").xpos[0] < robot.d.body("Link7_R").xpos[0]
        assert robot.palm_normal()[2] < -0.35
        if phase == "SPLIT":
            # The thumb and index straddle the handle near the blade heel.
            frame = robot.d.body("cleaver")
            sideways = -frame.xmat.reshape(3, 3)[:, 2]
            center = robot.d.geom("grip").xpos
            thumb = robot.d.body("right_finger1_link4").xpos
            index = robot.d.body("right_finger2_link1").xpos
            assert (thumb - center) @ sideways > 0.01
            assert (index - center) @ sideways < -0.01
            assert center[0] > robot.d.body("right_palm_link").xpos[0]

            assert robot.task.loads.min() > 0.08
            assert robot.events[-1]["peak_drag_n"] > 0
            assert robot.events[-1]["volume_error"] < 1e-6
    assert phase == "HOLD"
    assert len(robot.events) == 3 and len(robot.stocks) == 4
    assert robot.min_grasp_fingers >= 4
    assert np.linalg.norm(robot.d.joint("slice_1").qpos[:3] - robot.d.joint("stock").qpos[:3]) > 0.001
