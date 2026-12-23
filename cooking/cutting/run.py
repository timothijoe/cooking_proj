"""Record dynamics independently of the fixed-topology display model."""

import json
import xml.etree.ElementTree as ET
from copy import deepcopy

import mujoco as mj
import numpy as np

from ..assets import ROOT
from .batch import Batch, batch_scene
from .dual import Slicer
from .stock import add_mesh


def pose(data, name):
    b = data.body(name)
    return np.r_[b.xpos, b.xquat]


def dual(cycles, robot=None):
    r = robot if robot is not None else Slicer()
    rows = []
    robot_axes = r.m.nu
    initial = r.d.body("potato").xpos.copy()
    drift = 0.0
    for phase in r.run(cycles):
        d = r.d
        n = len(r.slices)
        gap = r.clearance()
        r.min_gap = min(r.min_gap, gap)
        if gap < 0.002:
            raise RuntimeError("Insufficient knife-hand clearance")
        drift = max(drift, np.linalg.norm(d.body("potato").xpos - initial))
        active = {f"stock_{n}": pose(d, "potato")}
        for j in range(1, n + 1):
            active[f"part_{j}"] = pose(d, f"slice_{j}")
        rows.append(
            (
                phase,
                d.time,
                d.qpos[:robot_axes].copy(),
                d.qvel[:robot_axes].copy(),
                active,
                r.task.loads.copy(),
            )
        )
    if len(r.slices) != cycles * 3 or drift >= 0.005 or phase != "HOLD":
        raise RuntimeError(f"Incomplete cuts or excessive drift: {drift}")
    root = deepcopy(r.root)
    root.find("worldbody").remove(root.find(".//body[@name='potato']"))
    root.find("contact").remove(root.find(".//exclude[@body2='potato']"))
    root.find("asset").remove(root.find(".//mesh[@name='potato']"))
    meshes = {f"stock_{i}": mesh for i, mesh in enumerate(r.stocks)}
    meshes.update({f"part_{i}": mesh for i, mesh in enumerate(r.slices, 1)})
    report = {
        "mode": "dual",
        "cycles": cycles,
        "events": r.events,
        "pieces": len(r.stocks),
        "min_knife_hand_y_mm": r.min_gap * 1000,
        "peak_stock_drift_mm": drift * 1000,
    }
    return root, meshes, rows, report


def batch(count):
    b = Batch(count)
    rows = []
    for phase in b.run():
        mj.mj_forward(b.m, b.d)
        active = {name: pose(b.d, name) for name in ["guide", *b.held, *b.free]}
        rows.append((phase, b.d.time, [], [], active, []))
    if len(b.free) != count * 3 or b.held:
        raise RuntimeError("Incomplete batch")
    return batch_scene(), b.meshes, rows, {"mode": "batch", "events": b.events, "pieces": len(b.free)}


def save(folder, root, meshes, rows, report):
    # Mocap bodies only replay measured segment poses. Unborn and retired meshes are below the floor.
    for name, mesh in meshes.items():
        body = ET.SubElement(root.find("worldbody"), "body", name=name, mocap="true")
        g = add_mesh(
            root, body, mesh, name, 0, ".94 .69 .31 1" if name.startswith("stock") else "1 .82 .46 1"
        )
        g.attrib.update(contype="0", conaffinity="0")
    names = [b.get("name") for b in root.findall(".//body[@mocap='true']")]
    ids = {name: i for i, name in enumerate(names)}
    poses = np.zeros((len(rows), len(names), 7))
    poses[:, :, 2] = -2
    poses[:, :, 3] = 1
    for i, row in enumerate(rows):
        for name, p in row[4].items():
            poses[i, ids[name]] = p
    phases, times, q, v, _, forces = zip(*rows)
    xml = ET.tostring(root, encoding="unicode").replace(str(ROOT.resolve()) + "/", "@ASSETS@/")
    (folder / "display.xml").write_text(xml)
    np.savez_compressed(
        folder / "rollout.npz",
        phase=phases,
        time_s=times,
        qpos=q,
        qvel=v,
        poses=poses,
        names=names,
        loads_n=forces,
    )
    report.update(success=True, duration_s=round(times[-1], 3), cuts=len(report["events"]))
    (folder / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "events"}), folder, flush=True)


def load(folder):
    xml = (folder / "display.xml").read_text().replace("@ASSETS@/", str(ROOT.resolve()) + "/")
    model = mj.MjModel.from_xml_string(xml)
    with np.load(folder / "rollout.npz") as a:
        trace = dict(a)
    return model, trace
