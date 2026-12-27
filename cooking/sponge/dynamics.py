"""Headless compression tests. Pressure is per undeformed projected area."""

import csv
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from . import ASSETS

PARAMETERS = json.loads((ASSETS / "parameters.json").read_text())


def foam_element(bottom=(0.0, 0.0, 0.0), *, mass=None, young=None, poisson=None, damping=None):
    """Return one free flexcomp positioned by its bottom centre in metres."""
    flex = ET.parse(ASSETS / "foam.xml").getroot()[0]
    bottom = np.asarray(bottom, dtype=float)
    if bottom.shape != (3,) or not np.isfinite(bottom).all():
        raise ValueError("Expected three finite coordinates")
    center = np.fromstring(flex.get("pos"), sep=" ") + bottom
    flex.set("pos", " ".join(map(str, center)))
    if mass is not None:
        flex.set("mass", str(mass))
    for key, value in [("young", young), ("poisson", poisson), ("damping", damping)]:
        if value is not None:
            flex.find("elasticity").set(key, str(value))
    return flex


def model_xml(kind, young, poisson, damping, mass, dt):
    root = ET.parse(ASSETS / "sponge.xml").getroot()
    w = root.find("worldbody")
    w.remove(w.find("include"))
    flex = foam_element(mass=mass, young=young, poisson=poisson, damping=damping)
    w.append(flex)
    root.find("option").set("timestep", str(dt))
    if kind == "uniform":
        w.remove(w.find("body"))
        root.remove(root.find("actuator"))
    return ET.tostring(root, encoding="unicode")


def determinants(x, tet):
    t = x[tet]
    return np.linalg.det(t[:, 1:] - t[:, :1])


def run(kind, out, levels, young=12000, poisson=0.12, damping=0.0015, mass=0.006, dt=0.0005):
    if kind not in ("uniform", "local") or dt not in (0.0005, 0.00025):
        raise ValueError("Invalid compression mode or time step")
    if not len(levels) or not np.isfinite(levels).all() or min(levels) <= 0 or np.any(np.diff(levels) <= 0):
        raise ValueError("Use increasing positive loads")
    if kind == "local" and max(levels) > PARAMETERS["probe_command_range_N"][1]:
        raise ValueError("Probe actuator control limit is 2.8 N")
    if not np.isfinite([mass, young, poisson, damping]).all() or not (
        mass > 0 and young > 0 and 0 <= poisson < 0.5 and damping >= 0
    ):
        raise ValueError("Invalid material parameters")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    xml = model_xml(kind, young, poisson, damping, mass, dt)
    (out / "model.xml").write_text(xml)
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    x0 = d.flexvert_xpos.copy()
    initial_z = d.xpos[m.body("probe").id, 2] if kind == "local" else None
    tet = m.flex_elem.reshape(-1, 4)
    v0 = determinants(x0, tet)
    radius = m.flex_radius[0]
    dims = np.ptp(x0, axis=0) + 2 * radius
    area = dims[0] * dims[1]
    top = np.flatnonzero(np.isclose(x0[:, 2], x0[:, 2].max()))
    bot = np.flatnonzero(np.isclose(x0[:, 2], x0[:, 2].min()))
    assert np.allclose(x0[top, :2], x0[bot, :2])
    c = np.argmin(np.linalg.norm(x0[top, :2], axis=1))
    # Tributary areas from the actual triangle connectivity. Integral of linear shape functions.
    shell = m.flex_shell.reshape(-1, 3)
    tris = shell[np.isin(shell, top).all(axis=1)]
    a, b, h = x0[tris].transpose(1, 0, 2)
    weights = np.zeros(len(x0))
    np.add.at(weights, tris, np.linalg.norm(np.cross(b - a, h - a), axis=1)[:, None] / 6)
    weights = weights[top] / weights.sum()
    nodes = m.flex_vertbodyid[top]
    assert len(np.unique(nodes)) == len(nodes) and min(nodes) > 0
    assert abs(weights.sum() - 1) < 1e-9
    # Raised cosine ramps, then holds, followed by a complete unload.
    times = PARAMETERS["phases_s"]
    phases = [(times["initial_rest"], 0.0, "rest")]
    for idx, val in enumerate(levels):
        phases.extend([(times["ramp_each"], val, "load"), (times["hold_each"], val, "hold" + str(idx + 1))])
    phases.extend([(times["release"], 0.0, "release"), (times["recovery"], 0.0, "recovered")])
    rows = []
    states = []
    summary = []
    prev = 0
    step = 0
    columns = [
        "s",
        "phase",
        "command",
        "normal_N",
        "nominal_kPa",
        "center_mm",
        "mean_mm",
        "corner_mm",
        "top_range_mm",
        "min_signed_ratio",
        "probe_travel_mm",
        "peak_speed_m_s",
    ]
    for duration, target, phase in phases:
        n = round(duration / dt)
        for j in range(n):
            u = prev + (target - prev) * (0.5 - 0.5 * np.cos(np.pi * j / n))
            if kind == "uniform":
                force = u * 1000 * area
                d.xfrc_applied[nodes, 2] = -weights * force
            else:
                d.ctrl[0] = u
            sample = step % round(0.005 / dt) == 0
            if sample:
                position = d.qpos.copy()
            mj.mj_step(m, d)
            # The current force and flexvert_xpos both correspond to the pre-integration state.
            if kind == "local":
                force = -d.qfrc_constraint[0]
                if not -0.009 < d.xpos[m.body("probe").id, 2] - initial_z < 0.009:
                    raise RuntimeError("Probe left the validated travel window")
            x = d.flexvert_xpos
            ratio = np.min(determinants(x, tet) / v0)
            if (
                not np.isfinite(x).all()
                or ratio <= 0
                or any(d.warning.number)
                or abs(d.time - (step + 1) * dt) > 1e-7
            ):
                raise RuntimeError(f"Invalid step {step}, J={ratio}, warnings={d.warning.number}")
            thickness = (x[top, 2] - x[bot, 2] + 2 * radius) * 1000
            travel = (initial_z - d.xpos[m.body("probe").id, 2]) * 1000 if kind == "local" else 0.0
            rows.append(
                [
                    step * dt,
                    phase,
                    u,
                    force,
                    force / area / 1000 if kind == "uniform" else "",
                    thickness[c],
                    thickness @ weights,
                    thickness[0],
                    np.ptp(x[top, 2]) * 1000,
                    ratio,
                    travel,
                    np.max(np.abs(d.qvel)),
                ]
            )
            if sample:
                states.append((step, position, x.copy()))
            step += 1
        if phase.startswith("hold") or phase in ("rest", "recovered"):
            tail = rows[-round(times["averaging_window"] / dt) :]
            s = {"phase": phase, "command": target}
            for k in [3, 5, 6, 7, 8, 10, 11]:
                s[columns[k]] = float(np.mean([r[k] for r in tail]))
            if kind == "uniform":
                s["nominal_kPa"] = target
            s["compression_mm"] = summary[0]["center_mm"] - s["center_mm"] if summary else 0.0
            summary.append(s)
            print(
                phase,
                {
                    k: round(s[k], 5)
                    for k in [
                        "normal_N",
                        "center_mm",
                        "mean_mm",
                        "corner_mm",
                        "compression_mm",
                        "peak_speed_m_s",
                    ]
                },
                flush=True,
            )
        prev = target
    with (out / "trace.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(columns)
        w.writerows(rows)
    np.savez_compressed(
        out / "trajectory.npz",
        step=[s[0] for s in states],
        qpos=[s[1] for s in states],
        xyz=[s[2] for s in states],
        xyz0=x0,
        top=top,
        bottom=bot,
        triangles=shell,
    )
    data = {
        "calibration_status": "simulation_only",
        "mujoco": mj.__version__,
        "mode": kind,
        "command_unit": "kPa" if kind == "uniform" else "N",
        "dt": dt,
        "young_pa": young,
        "poisson": poisson,
        "damping_s": damping,
        "mass_kg": mass,
        "dims_mm": (dims * 1e3).tolist(),
        "nodes": m.nflexvert,
        "tetrahedra": m.nflexelem,
        "min_signed_ratio": float(min(r[9] for r in rows)),
        "warning_count": int(sum(d.warning.number)),
        "samples": len(rows),
        "states": summary,
    }
    (out / "summary.json").write_text(json.dumps(data, indent=2) + "\n")
    return data
