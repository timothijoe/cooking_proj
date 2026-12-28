"""Offline lateral tracking of an unguarded Wuji 2 right hand. No cutting DOF."""

import argparse
import itertools
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from ..cutting.setup750 import EDGE, KIT, add_cleaver, axes, quat
from ..cutting.stock import numbers
from .right_hand import FINGERS, PALM, Planner, scene
from .transfer import DT, Alternating, ease, estimate

DIGITS = ("thumb", *FINGERS, "pinky")
START_Y = 0.028
# Height above table, tilt toward hand and yaw. The same arm and hand plan
# is used across poses. In the release control, preload stops at lift onset.
CASES = {
    "vertical53": (53, 0, 0),
    "vertical58": (58, 0, 0),
    "vertical39": (39, 0, 0),
    "oblique39": (39, 13, -5),
    "oblique40": (40, 13, -5),
    "release39": (39, 13, -5),
}


def blade_points():
    data = np.fromfile(
        KIT / "cleaver/cleaver_mm.stl",
        offset=84,
        dtype=[("normal", "<f4", 3), ("xyz", "<f4", 9), ("attr", "<u2")],
    )
    p = np.unique(data["xyz"].reshape(-1, 3), axis=0)
    steel = p[(p[:, 0] >= 102.5) & (abs(p[:, 2]) <= 3)].astype(float) * 0.001
    edge = steel[np.isclose(steel[:, 2], 0.00028) & (steel[:, 1] < -0.07)]
    if len(edge) != 105 or not np.allclose(edge[edge[:, 1].argmin(), :2], EDGE[:2]):
        raise ValueError("Unexpected V1 steel profile")
    return steel, edge


def knife_scene(height_mm, tilt=0, yaw=0):
    root = ET.fromstring(scene())
    world = root.find("worldbody")
    angle = np.deg2rad(tilt)
    sn, cs = np.sin(angle), np.cos(angle)
    R = np.array([[1, 0, 0], [0, -sn, -cs], [0, cs, -sn]])
    R = axes([0, 0, yaw]) @ R
    tip = [0, START_Y + 0.015 * sn, height_mm / 1000 + 0.00028 * sn]
    tool = ET.Element("body", name="knife", quat=quat(R), pos=numbers(tip - R @ EDGE))
    world.insert(list(world).index(world.find("flexcomp")), tool)
    ET.SubElement(
        tool, "joint", type="slide", axis=numbers(-R[1]), name="lateral", range="-.004 .020", damping="2"
    )
    steel, _ = blade_points()
    ET.SubElement(root.find("asset"), "mesh", name="steel", vertex=numbers(steel))
    # Bit 1 is shared by the hand and foam. The arm has bit 8, the table bit 2.
    ET.SubElement(
        tool,
        "geom",
        name="blade",
        type="mesh",
        mesh="steel",
        mass=".205",
        rgba="0 0 0 0",
        contype="512",
        conaffinity="11",
        priority="1",
        solref=".006 1",
        solimp=".82 .95 .0005",
        friction=".3 .005 .0001",
    )
    ET.SubElement(
        tool,
        "geom",
        name="grip",
        type="box",
        pos=".057 -.014 0",
        size=".051 .013 .0105",
        mass=".095",
        rgba="0 0 0 0",
        contype="512",
        conaffinity="11",
    )
    add_cleaver(root, tool)
    return ET.tostring(root, encoding="unicode")


class Monitor:
    def __init__(self, m):
        self.blade = m.geom("blade").id
        self.grip = m.geom("grip").id
        self.table = m.geom("table").id
        self.groups = np.full(m.ngeom, -1)
        self.pads = set()
        for g in np.flatnonzero(m.geom_contype):
            name = m.body(m.geom_bodyid[g]).name
            for j, finger in enumerate(DIGITS):
                if name.startswith("r_" + finger + "_"):
                    self.groups[g] = j
                    if name.endswith(("distal", "tip_sensor_frame")):
                        self.pads.add(g)
        self.ids = [np.flatnonzero(self.groups == j).tolist() for j in range(5)]
        self.wrench = np.empty(6)
        self.edge = blade_points()[1][:, :2] - EDGE[:2]

    def sample(self, m, d):
        forces = np.zeros((2, 5))
        h = np.inf
        index_h = np.inf
        center = np.zeros((2, 3))
        face = 0.0
        part = -1
        for i in np.flatnonzero(d.contact.geom.max(axis=1) > self.table):
            c = d.contact[i]
            x, y = sorted(c.geom)
            mj.mj_contactForce(m, d, i, self.wrench)
            f = self.wrench[0]
            if x < 0 and y in self.pads:
                forces[0, self.groups[y]] += f
            elif y == self.blade and self.groups[x] >= 0:
                j = self.groups[x]
                forces[1, j] += f
                if j in (1, 2) and f > 0:
                    center[j - 1] += f * c.pos
                    local = d.body("knife").xmat.reshape(3, 3).T @ (c.pos - d.body("knife").xpos)
                    above = local[1] - EDGE[1] - np.interp(local[0] - EDGE[0], *self.edge.T)
                    if j == 1:
                        index_h = min(index_h, above)
                        continue
                    h = min(h, above)
                    part = x
                    if above > 0.0092 and abs(c.frame[:3] @ d.body("knife").xmat.reshape(3, 3)[:, 2]) > 0.97:
                        face += f
            else:
                raise RuntimeError(f"Unexpected contact {x} {y}")

        def gap(j):
            return min(mj.mj_geomDistance(m, d, g, self.blade, 0.1, None) for g in self.ids[j])

        for j in (1, 2):
            if forces[1, j] > 0:
                center[j - 1] /= forces[1, j]
        return np.r_[
            d.body("knife").xpos[1],
            forces.ravel(),
            face,
            h,
            gap(1),
            gap(2),
            part,
            index_h,
            gap(3),
            gap(0),
            gap(4),
            center.ravel(),
        ]


def simulate(height_mm, tilt=0, yaw=0, *, release=False):
    force = 0.12
    xml = knife_scene(height_mm, tilt, yaw)
    m = mj.MjModel.from_xml_string(xml)
    p, d = Planner(m), mj.MjData(m)
    monitor = Monitor(m)
    a = Alternating()
    d.qpos[:27] = p.solve(a.wrist, a.points)
    d.ctrl[:] = d.qpos[:27]
    mj.mj_forward(m, d)
    loads = np.zeros(3)
    rows = []
    n = round(DT / m.opt.timestep)
    assert m.joint("lateral").qposadr[0] == 27 and n == 10
    for k in range(640):
        wrist = d.body("r_mount")
        # Delay only the initial switch to allow the slide to approach and settle.
        if a.phase == "press":
            if a.step == 0 and k < 300:
                a.stable = 0
            if a.step == 1 and a.stable == 35 and np.all((loads > 0.20) & (loads < 0.42)):
                # The next call to advance() would start the second swing.
                break
        a.advance(loads, wrist.xpos[1])
        if release and a.phase == "move":
            force = 0.0
        transformed = a.wrist + (a.points - wrist.xpos) @ wrist.xmat.reshape(3, 3) @ PALM.T
        q = p.solve(a.wrist, transformed, a.follow)
        d.ctrl[:] = q + d.qfrc_bias[:27] / m.actuator_gainprm[:, 0]
        if np.any((d.ctrl < m.actuator_ctrlrange[:, 0]) | (d.ctrl > m.actuator_ctrlrange[:, 1])):
            raise RuntimeError("Servo target outside limits")
        prev = d.qpos[:27].copy()
        subs = []
        for _ in range(n):
            # Only the slide receives a constant preload, no finger tracking signal.
            d.qfrc_applied[27] = (
                force * ease((d.time - 0.35) / 0.10) - 8 * (1 - ease((d.time - 1.15) / 0.15)) * d.qvel[27]
            )
            mj.mj_step(m, d)
            subs.append(monitor.sample(m, d))
        mj.mj_forward(m, d)
        loads += 0.25 * (estimate(m, d, p.tips, prev) - loads)
        rows.append(
            {
                "time": d.time,
                "phase": a.phase,
                "step": a.step,
                "qpos": d.qpos.copy(),
                "ctrl": d.ctrl.copy(),
                "subs": subs,
                "loads": loads.copy(),
                "tips": d.xpos[p.tips],
                "wrist": wrist.xpos.copy(),
                "foam": d.flexvert_xpos.mean(axis=0),
            }
        )
    else:
        raise RuntimeError("Placement timeout")
    if d.warning.number.any():
        raise RuntimeError("Did not complete the first placement cleanly")
    data = {key: np.asarray([r[key] for r in rows]) for key in rows[0]}
    return xml, data


# Each row covers one physics substep. Distances and times are SI.
COLUMNS = [
    "knife_y",
    *["foam_" + f for f in DIGITS],
    *["knife_" + f for f in DIGITS],
    "middle_face_N",
    "middle_above_edge",
    "index_gap",
    "middle_gap",
    "middle_geom",
    "index_above_edge",
    "ring_gap",
    "thumb_gap",
    "pinky_gap",
    *[digit + "_" + axis for digit in ("index", "middle") for axis in "xyz"],
]


def edge_gaps(xml, qpos):
    """Offline distances to the curved, 0.56 mm wide cutting lip, at 5 ms intervals.

    Tile the STL edge with thin boxes. They are present only in this measurement
    model, have zero mass and collision bits, and cannot affect the trajectory.
    """
    root = ET.fromstring(xml)
    knife = root.find("worldbody/body[@name='knife']")
    _, edge = blade_points()
    for i, (p, q) in enumerate(itertools.pairwise(edge)):
        vec = q - p
        center = (p + q) / 2
        center[2] = 0
        ET.SubElement(
            knife,
            "geom",
            type="box",
            name=f"lip_{i}",
            pos=numbers(center),
            euler=numbers([0, 0, np.arctan2(vec[1], vec[0])]),
            size=numbers([np.linalg.norm(vec) / 2, 0.000005, 0.00028]),
            contype="0",
            conaffinity="0",
            rgba="0 0 0 0",
            mass="0",
        )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    ids = Monitor(m).ids
    lip = [m.geom(f"lip_{i}").id for i in range(len(edge) - 1)]
    results = []
    for q in qpos:
        d.qpos[:] = q
        mj.mj_forward(m, d)
        # Rank by bounding sphere lower bound before querying convex distances.
        row = []
        for digit in (1, 2, 3):
            best = 0.12
            for g in ids[digit]:
                lb = (
                    np.linalg.norm(d.geom_xpos[lip] - d.geom_xpos[g], axis=1)
                    - m.geom_rbound[g]
                    - m.geom_rbound[lip]
                )
                for j in np.flatnonzero(lb < best):
                    best = min(best, mj.mj_geomDistance(m, d, g, lip[j], 0.15, None))
            row.append(best)
        results.append(row)
    return np.array(results)


def summarize(data, params, *, release=False):
    s = int(np.argmax(data["phase"] == "move"))
    h, tilt, yaw = params
    b = data["subs"][s:].reshape(-1, len(COLUMNS))
    dt = DT / data["subs"].shape[1]
    f = b[:, 8]
    hits = np.flatnonzero(b[:, 7] > 0)

    def minimum(arr):
        return float(np.min(arr[np.isfinite(arr)]) * 1e3) if np.isfinite(arr).any() else None

    peak = (b[0, 0] - b[:, 0].min()) * 1000
    dist = (data["qpos"][-1, 27] - data["qpos"][s - 1, 27]) * 1e3
    mid = f > 0
    return {
        "initial_middle_gap_mm": data["subs"][0, 0, 14] * 1000,
        "approach_peak_N": data["subs"][:s, :, 8].max(),
        "initial_y_mm": START_Y * 1000,
        "height_mm": h,
        "tilt_deg": tilt,
        "yaw_deg": yaw,
        "preload_N": 0.0 if release else 0.12,
        "start_sample": s,
        "start_s": round(s * DT, 6),
        "duration_s": len(b) * dt,
        "physics_steps": len(b),
        "knife_peak_mm": peak,
        "knife_net_mm": dist,
        "wrist_net_mm": 1000 * (data["wrist"][s - 1, 1] - data["wrist"][-1, 1]),
        "tip_net_mm": (1000 * (data["tips"][s - 1, :, 1] - data["tips"][-1, :, 1])).tolist(),
        "middle_contact_steps": int(mid.sum()),
        "middle_contact_fraction": mid.mean(),
        "middle_face_steps": int((b[:, 11] > 0).sum()),
        "middle_min_N": f.min(),
        "middle_peak_N": f.max(),
        "middle_min_above_edge_mm": minimum(b[:, 12]),
        "middle_max_open_mm": max(0.0, 1000 * b[:, 14].max()),
        "index_min_gap_mm": minimum(b[:, 13]),
        "index_min_above_edge_mm": minimum(b[:, 16]),
        "index_closest_s": b[:, 13].argmin() * dt,
        "index_peak_N": b[:, 7].max(),
        "index_contact_steps": len(hits),
        "index_first_last_s": [int(hits[0]) * dt, int(hits[-1]) * dt] if len(hits) else [],
        "index_loaded_ms": len(hits) * dt * 1000,
        "other_min_gap_mm": dict(zip(("ring", "thumb", "pinky"), (b[:, 17:20].min(axis=0) * 1000).tolist())),
        "finger_peak_N": dict(zip(DIGITS, b[:, 6:11].max(axis=0).tolist())),
        "min_lip_gap_mm_5ms": dict(zip(FINGERS, (data["lip_gap"].min(axis=0) * 1e3).tolist())),
        "support_min_N": b[:, 3:5].min(),
        "foam_xy_drift_mm": 1000
        * np.linalg.norm(data["foam"][s - 1 :, :2] - data["foam"][s - 1, :2], axis=1).max(),
        "face_only_follow": bool(
            (b[:, 11] > 0.01).all()
            and np.allclose(b[:, 11], f)
            and (b[:, [6, 7, 9, 10]] == 0).all()
            and (b[:, [13, 17, 18, 19]] > 0).all()
            and dist > 0
        ),
    }


def run(folder, case):
    params = CASES[case]
    folder.mkdir(parents=True, exist_ok=False)
    h, tilt, yaw = params
    release = case == "release39"
    xml, data = simulate(h, tilt=tilt, yaw=yaw, release=release)
    (folder / "model.xml").write_text(xml)
    s = int(np.argmax(data["phase"] == "move"))
    data["lip_gap"] = edge_gaps(xml, data["qpos"][s - 1 :])
    data["columns"] = np.asarray(COLUMNS)
    np.savez_compressed(folder / "trajectory.npz", **data)
    report = summarize(data, params, release=release)
    (folder / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(
        case,
        report["face_only_follow"],
        report["knife_net_mm"],
        report["index_min_gap_mm"],
        report["min_lip_gap_mm_5ms"],
        flush=True,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument("--case", choices=CASES, default="oblique39")
    args = cli.parse_args()
    run(args.out, args.case)
