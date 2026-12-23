"""Joint position servos, damped IK and contact feedback (SI units)."""

import mujoco as mj
import numpy as np

from .scene import FINGERS, HOME, Models, build


def vector(x, shape):
    a = np.asarray(x, float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"Expected finite values of shape {shape}")
    return a


class Chain:
    def __init__(self, model, names):
        ids = [model.joint(name).id for name in names]
        self.q, self.v = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
        self.u = np.array([np.flatnonzero(model.actuator_trnid[:, 0] == j).item() for j in ids])
        self.low = np.maximum(model.jnt_range[ids, 0], model.actuator_ctrlrange[self.u, 0])
        self.high = np.minimum(model.jnt_range[ids, 1], model.actuator_ctrlrange[self.u, 1])

    def check(self, q):
        q = vector(q, self.q.shape)
        if np.any(q < self.low) or np.any(q > self.high):
            raise ValueError("Joint limit exceeded")
        return q


class Robot:
    build = staticmethod(build)

    def __init__(self, *, models=None, height=0.052, dual=False):
        models = models or Models()
        self.models, self.height = models, height
        self.m = m = self.build(models, height=height, dual=dual)
        self.d, self.scratch = mj.MjData(m), mj.MjData(m)
        sides = ("left", "right") if dual else ("left",)
        self.arms = {s: Chain(m, [f"{s}_joint{i}" for i in range(1, 8)]) for s in sides}
        self.left = self.arms["left"]
        names = ["l_thumb_" + j for j in ("cmc_flex", "cmc_abd", "mcp", "ip")]
        names.extend(
            f"l_{f}_{j}" for f in (*FINGERS, "pinky") for j in ("mcp_flex", "mcp_abd", "pip", "dip")
        )
        self.hand = Chain(m, names)
        self.phalanges = np.array(
            [[m.joint(f"l_{f}_{joint}").id for joint in ("pip", "dip")] for f in FINGERS]
        )
        self.ends = [m.site(f"l_{name}_tip").id for name in FINGERS]
        self.tips = [m.site(name + "_pad").id for name in FINGERS]
        self.board = m.geom("board").id
        self.food = m.geom("food").id
        self.pads = {
            m.body(f"l_{name}_{part}").id: i
            for i, name in enumerate(FINGERS)
            for part in ("distal", "tip_sensor_frame")
        }
        self.reset(HOME, np.radians([0, -15, 55, 25] + [15, 0, 80, 24] * 3 + [10, 10, 65, 35]))

    def reset(self, arm, hand):
        mj.mj_resetData(self.m, self.d)
        self.d.qpos[self.left.q] = self.left.check(arm)
        self.d.qpos[self.hand.q] = self.hand.check(hand)
        mj.mj_forward(self.m, self.d)
        self.targets = self.d.qpos[self.m.jnt_qposadr[self.m.actuator_trnid[:, 0]]].copy()

    def command(self, *, left=None, right=None, hand=None):
        updates = []
        for name, q in (("left", left), ("right", right), ("hand", hand)):
            if q is not None:
                group = self.hand if name == "hand" else self.arms[name]
                updates.append((group.u, group.check(q)))
        for ids, q in updates:
            self.targets[ids] = q

    def profile_angles(self):
        """Middle and distal bone angles from downward vertical in the YZ plane."""
        joints = self.d.xanchor[self.phalanges]
        points = np.concatenate((joints, self.d.site_xpos[self.ends, None, :]), axis=1)
        v = np.diff(points, axis=1)
        return np.degrees(np.arctan2(v[:, :, 1], -v[:, :, 2]))

    def allowed_stock_contact(self, other):
        return other == self.board

    def check_board(self, other):
        raise RuntimeError("Robot contacted the board")

    def forces(self):
        """Normal forces on distal meshes against food only."""
        loads, wrench = np.zeros(3), np.empty(6)
        for i, c in enumerate(self.d.contact):
            if self.board in c.geom and self.food not in c.geom:
                self.check_board(c.geom1 if c.geom2 == self.board else c.geom2)
            if self.food in c.geom:
                other = c.geom1 if c.geom2 == self.food else c.geom2
                finger = self.pads.get(self.m.geom_bodyid[other])
                if finger is None:
                    if not self.allowed_stock_contact(other):
                        raise RuntimeError("Unintended contact with potato")
                else:
                    mj.mj_contactForce(self.m, self.d, i, wrench)
                    loads[finger] += wrench[0]
        return loads

    def before_step(self):
        """Optional external loads for a task-specific tool."""

    def step(self, steps=5):
        if not isinstance(steps, int) or steps < 1:
            raise ValueError("Expected a positive number of steps")
        m, d = self.m, self.d
        loads = np.zeros(3)
        dofs = m.jnt_dofadr[m.actuator_trnid[:, 0]]
        for _ in range(steps):
            ctrl = self.targets + d.qfrc_bias[dofs] / m.actuator_gainprm[:, 0]
            d.ctrl[:] = np.clip(ctrl, *m.actuator_ctrlrange.T)
            self.before_step()
            mj.mj_step(m, d)
            if d.warning.number.any() or not np.isfinite(d.qvel).all() or not np.isfinite(d.qpos).all():
                raise RuntimeError("Unstable MuJoCo step")
            loads += self.forces()
        mj.mj_forward(m, d)
        return loads / steps

    def fk(self, q, side="left"):
        self.scratch.qpos[self.arms[side].q] = self.arms[side].check(q)
        mj.mj_kinematics(self.m, self.scratch)
        b = self.scratch.body(side + "_link7")
        return b.xpos.copy(), b.xmat.reshape(3, 3).copy()

    def ik(self, pos, rot, seed, side="left"):
        """Flange pose IK, in a separate state so planning never moves the arm."""
        a = self.arms[side]
        pos, rot = vector(pos, (3,)), vector(rot, (3, 3))
        if not np.allclose(rot.T @ rot, np.eye(3)) or np.linalg.det(rot) < 0:
            raise ValueError("Invalid rotation")
        q = a.check(seed).copy()
        jac = np.empty((6, self.m.nv))
        for _ in range(80):
            p, r = self.fk(q, side)
            quat, delta = np.empty(4), np.empty(3)
            mj.mju_mat2Quat(quat, (rot @ r.T).ravel())
            mj.mju_quat2Vel(delta, quat, 1.0)
            error = np.concatenate((pos - p, delta))
            if np.linalg.norm(error) < 1e-6:
                return q
            mj.mj_comPos(self.m, self.scratch)
            mj.mj_jacBody(self.m, self.scratch, jac[:3], jac[3:], self.m.body(side + "_link7").id)
            j = jac[:, a.v]
            dq = j.T @ np.linalg.solve(j @ j.T + 1e-5 * np.eye(6), error)
            q = np.clip(q + np.clip(dq, -0.1, 0.1), a.low, a.high)
        raise ValueError("Unreachable arm pose")

    def fingers(self, arm, seed, tips, dip):
        """Solve 3-D tip positions with explicitly prescribed DIP angles."""
        m, s, h = self.m, self.scratch, self.hand
        s.qpos[self.left.q] = self.left.check(arm)
        q = h.check(seed).copy()
        q[[7, 11, 15]] = vector(dip, (3,))
        tips = vector(tips, (3, 3))
        jac = np.empty((3, m.nv))
        for _ in range(15):
            s.qpos[h.q] = h.check(q)
            mj.mj_kinematics(m, s)
            mj.mj_comPos(m, s)
            bodies = m.site_bodyid[self.tips]
            offsets = np.einsum("ijk,ik->ij", s.xmat[bodies].reshape(-1, 3, 3), m.site_pos[self.tips])
            points = s.xpos[bodies] + offsets
            err = tips - points
            if np.max(np.abs(err)) < 1e-6:
                return q
            for k, body in enumerate(bodies):
                idx = slice(4 * k + 4, 4 * k + 7)
                mj.mj_jac(m, s, jac, None, points[k], body)
                dq = np.linalg.solve(jac[:, h.v[idx]], err[k])
                q[idx] += np.clip(dq, -0.12, 0.12)
            q = np.clip(q, h.low, h.high)
        raise ValueError("Unreachable fingertip targets")
