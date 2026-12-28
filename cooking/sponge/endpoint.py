"""Kinematic guide point on the middle phalanx. No guard or knife dynamics."""

import mujoco as mj
import numpy as np

# Vertex 205 of Guard/g72 in wuji21-symmetric/archive-20261227-212426,
# expressed once in the right middle phalanx frame. The same vertex was the
# leading one at the start of the original, unmodified sponge trajectory.
BODY = "r_middle_finger_middle"
LOCAL_A = np.array([-0.009765664390930927, -0.015043817708211601, -0.033661356002957665])


def point(body):
    return body.xpos + body.xmat.reshape(3, 3) @ LOCAL_A


class EndpointIK:
    """Use the fourth DOF of the middle finger after the usual three-tip solve."""

    def __init__(self, planner):
        self.p = planner
        self.middle = planner.scratch.body(BODY)
        self.tip = planner.tips[1]
        self.j_tip = np.empty((3, planner.m.nv))
        self.j_point = np.empty_like(self.j_tip)

    def refine(self, target_tip, retreat):
        m, s = self.p.m, self.p.scratch
        # Anchor in the same IK frame as the targets, before servo deflection.
        if retreat is None:
            self.origin = point(self.middle)[1]
            return s.qpos[:27].copy()
        for _ in range(8):
            pos = point(self.middle)
            error = np.r_[target_tip - s.xpos[self.tip], self.origin - retreat - pos[1]]
            if np.max(np.abs(error)) < 1e-7:
                return s.qpos[:27].copy()
            mj.mj_comPos(m, s)
            mj.mj_jacBody(m, s, self.j_tip, None, self.tip)
            mj.mj_jac(m, s, self.j_point, None, pos, self.middle.id)
            jac = np.vstack((self.j_tip, self.j_point[1]))[:, 15:19]
            s.qpos[15:19] += np.linalg.solve(jac, error)
            mj.mj_kinematics(m, s)
        raise RuntimeError("Middle finger endpoint IK did not converge")


def audit(data, starts):
    """Maximum loss of retreat from any prior peak, including across both steps."""
    y = data["a_y"]
    n = y.shape[1]
    # y[k,0] is the state immediately before the first substep in row k.
    s = (starts[0] + 1) * n
    raw = np.r_[y.ravel(), data["a_end_y"][-1]][s:]
    if not np.isfinite(raw).all():
        raise ValueError("Invalid endpoint log")
    travel = (raw[0] - raw) * 1000
    boundaries = [(k - starts[0]) * n for k in starts] + [len(travel) - 1]
    reverse = np.maximum.accumulate(travel) - travel
    return {
        "sample_ms": round(data["time"][0] / n * 1000, 8),
        "max_reverse_mm": float(reverse.max()),
        "reverse_peak_time_s": float(reverse.argmax() * data["time"][0] / n),
        "negative_steps": int(np.count_nonzero(np.diff(travel) < 0)),
        "retreat_mm": travel[boundaries].tolist(),
        "round_max_reverse_mm": [
            float((np.maximum.accumulate(segment) - segment).max())
            for segment in (travel[: boundaries[2] + 1], travel[boundaries[2] :])
        ],
    }
