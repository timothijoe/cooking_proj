"""One-way joint observations. No hardware or middleware imports."""

from collections import deque
import math
from threading import Lock

JOINTS = {
    "A": tuple(f"Joint{i}_L" for i in range(1, 8)),
    "B": tuple(f"right_joint{i}" for i in range(1, 8)),
    "left": tuple(f"left_finger{i}_joint{j}" for i in range(1, 6) for j in range(1, 5)),
    "right": ("r_thumb_cmc_flex", "r_thumb_cmc_abd", "r_thumb_mcp", "r_thumb_ip")
    + tuple(f"r_{finger}_{axis}" for finger in ("index_finger", "middle_finger", "ring_finger", "pinky")
            for axis in ("mcp_flex", "mcp_abd", "pip", "dip")),
}


def angles(side, values):
    q = tuple(map(float, values))
    if len(q) != len(JOINTS[side]) or any(not math.isfinite(x) or abs(x) > math.tau for x in q):
        raise ValueError("Bad joint vector or units")
    return q


def arm_frames(packet):
    if not isinstance(packet, dict) or packet.get("schema") != "omi-sdk04-feedback-v1" or packet.get("valid") is not True:
        return
    side = packet.get("arm")
    if side not in ("A", "B") or packet.get("control_fault"):
        return
    if any(type(packet.get(k)) is not int or packet[k] <= 0 for k in ("host_ns", "rt_frame")):
        return
    # Legacy receivers publish only the selected arm. Never split the padded
    # 14-vector on /tj/info/joint_feedback.
    observed = packet.get("observed_arms_deg")
    observed = dict(observed) if isinstance(observed, dict) else {}
    observed[side] = packet.get("q_deg")
    for key in ("A", "B"):
        if isinstance(observed.get(key), (list, tuple)):
            try:
                q = angles(key, map(math.radians, observed[key]))
            except (ValueError, TypeError, OverflowError):
                continue
            if any(q):
                yield key, packet["host_ns"], packet["rt_frame"], q


def hand_angles(side, frame, nid_to_index=None):
    if side == "left":
        return angles(side, frame.position)
    if side != "right" or len(frame.joints) != 20:
        raise ValueError("Expected exactly 20 Wuji 2 joint records")
    table = {nid_to_index(j.nid): j.position for j in frame.joints}
    if set(table) != set(range(20)):
        raise ValueError("Duplicate or missing Wuji 2 joint id")
    return angles(side, [table[i] for i in range(20)])


class JointMirror:
    """Causal host-time matching. Expired/missing groups revert to the labelled prior."""

    def __init__(self, model, key=0, max_age_ms=50, pair_arms=False):
        self.prior = model.key_qpos[key].copy()
        self.pair_arms = pair_arms
        self.max_age = int(max_age_ms * 1e6)
        self.indices = {k: [int(model.joint(n).qposadr[0]) for n in names] for k, names in JOINTS.items()}
        if len(set(sum(self.indices.values(), []))) != 54:
            raise ValueError("Non-unique joint mapping")
        self.history = {key: deque(maxlen=2048) for key in JOINTS}
        self.lock = Lock()

    def accept(self, side, stamp, seq, values):
        if type(stamp) is not int or stamp <= 0 or type(seq) is not int or seq < 0:
            return False
        q = angles(side, values)
        with self.lock:
            rows = self.history[side]
            if rows and (stamp <= rows[-1][0] or seq == rows[-1][1]):
                return False
            rows.append((stamp, seq, q))
        return True

    def apply(self, model, data, stamp):
        import mujoco
        data.qpos[:] = self.prior
        used = {}
        with self.lock:
            selected = {}
            for side, rows in self.history.items():
                row = next((r for r in reversed(rows) if r[0] <= stamp), None)
                if row is not None and stamp - row[0] <= self.max_age:
                    selected[side] = row
            if self.pair_arms and "A" in selected:
                # RT timestamp of A may precede the ROS timestamp of B.
                # Use the newest complete pair; keep B alone if none is valid.
                selected.pop("A")
                recent = {r[1]: r for r in reversed(self.history["B"])
                          if 0 <= stamp - r[0] <= self.max_age}
                for left in reversed(self.history["A"]):
                    if left[0] < stamp - self.max_age:
                        break
                    if left[0] <= stamp and left[1] in recent:
                        selected["A"], selected["B"] = left, recent[left[1]]
                        break
            for side, row in selected.items():
                data.qpos[self.indices[side]] = row[2]
                used[side] = dict(ns=row[0], seq=row[1], age_ms=(stamp-row[0])/1e6)
        mujoco.mj_forward(model, data)
        return used
