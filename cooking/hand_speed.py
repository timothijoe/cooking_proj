"""Measure gloved-hand transfers from saved MuJoCo samples, never a hardware driver."""

import argparse
import copy
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from .cutting.run import load
from .cutting.setup750 import GLOVE
from .scene import FINGERS


def horizontal(y_mm, seconds):
    """Use first crossings of the running maximum, including tracking lag."""
    travel = y_mm - y_mm[0]
    if travel[-1] <= 0 or np.any(np.diff(seconds) <= 0):
        raise ValueError("Expected positive Y transfer and increasing timestamps")
    progress = np.maximum.accumulate(travel)

    def crossing(value):
        i = np.searchsorted(progress, value)
        return np.interp(value, progress[i - 1 : i + 1], seconds[i - 1 : i + 1])

    t10, t90 = (crossing(scale * travel[-1]) for scale in (0.1, 0.9))
    return {
        "travel_mm": travel[-1],
        "central_ms": (t90 - t10) * 1000,
        "peak_y_mm_s": np.max(np.diff(travel) / np.diff(seconds)),
    }


def measure(folder):
    m, t = load(folder)
    d = mj.MjData(m)
    sites = [m.site(name + "_pad").id for name in FINGERS]
    limits = {
        j.get("name"): float(j.find("limit").get("velocity"))
        for j in ET.parse(GLOVE / "urdf/left_with_glove.urdf").iter("joint")
        if j.find("limit") is not None and any(f in j.get("name") for f in FINGERS)
    }
    dofs = [m.jnt_dofadr[m.joint(name).id] for name in limits]
    phase, times = t["phase"], t["time_s"]
    # Measure loaded wrist travel separately from the unloaded fingertip transfers.
    loaded = []
    for i in np.flatnonzero((phase == "FEED_GUARD") & (np.roll(phase, 1) != "FEED_GUARD")):
        j = i + np.flatnonzero(phase[i:] != "FEED_GUARD")[0]
        y, pads = [], []
        for q in t["qpos"][i - 1 : j]:
            d.qpos[:] = q
            mj.mj_fwdPosition(m, d)
            y.append(d.body("l_wrist").xpos[1] * 1000)
            pads.append(d.site_xpos[sites] * 1000)
        loaded.append(
            {
                "start_s": times[i - 1],
                "motion_ms": (times[j - 1] - times[i - 1]) * 1000,
                "wrist": horizontal(np.asarray(y), times[i - 1 : j]),
                "min_pad_load_n": t["loads_n"][i:j].min(),
                "max_pad_travel_mm": np.linalg.norm(np.asarray(pads) - pads[0], axis=2).max(),
            }
        )
    events = []
    for i in np.flatnonzero((phase == "RELEASE_MOVE") & (np.roll(phase, 1) != "RELEASE_MOVE")):
        j = i + np.flatnonzero(phase[i:] != "RELEASE_MOVE")[0]
        h = j + np.flatnonzero(phase[j:] == "HOLD")[0]
        end = h + np.count_nonzero(np.cumprod(phase[h:] == "HOLD"))
        points = []
        for q in t["qpos"][i - 1 : j]:
            d.qpos[:] = q
            mj.mj_fwdPosition(m, d)
            points.append(d.site_xpos[sites] * 1000)
        points = np.array(points)
        velocities = np.abs(t["qvel"][i:j, dofs]).max(0)
        fingers = {}
        for k, name in enumerate(FINGERS):
            fingers[name] = horizontal(points[:, k, 1], times[i - 1 : j])
            fingers[name]["rise_mm"] = points[:, k, 2].max() - points[0, k, 2]
        events.append(
            {
                "start_s": times[i - 1],
                "move_ms": 1000 * (times[j - 1] - times[i - 1]),
                "regulation_ms": 1000 * (times[h - 1] - times[j - 1]),
                "total_ms": 1000 * (times[end - 1] - times[i - 1]),
                "pads": fingers,
                "peak_load_n": np.max(t["loads_n"][i:end]),
                "peak_joint_rad_s": dict(zip(limits, velocities, strict=True)),
                "peak_urdf_ratio": np.max(velocities / list(limits.values())),
            }
        )
    if not events:
        raise ValueError("No transfer in this recording")
    return {
        "loaded_retreats": loaded,
        "physics_step_s": m.opt.timestep,
        "reference_rad_s": limits,
        "events": events,
    }


def compare_inertia():
    """Replay the first 30-series transfer from one state with identical targets."""
    from .assets import OUTPUTS, PROJECT
    from .coupled import Coupled
    from .touch import Touch, configure_timing

    class Probe(Coupled):
        def step(self, steps=5):
            if self.task.phase == "RELEASE_MOVE":
                if not self.commands:
                    self.initial = copy.copy(self.d)
                self.commands.append(self.targets.copy())
            return super().step(steps)

    req = json.loads((OUTPUTS / "learning28/sample.json").read_text())
    timing = json.loads((PROJECT / "manifests/tempo30.json").read_text())
    r = Probe(configure_timing(req["policy"], timing), req["seed"])
    r.task.reseat_policy = Touch(json.loads((OUTPUTS / "learned29/touch.json").read_text()))
    r.commands = []
    positions = []
    for phase in r.run(3):
        if phase == "RELEASE_MOVE":
            positions.append(r.d.qpos.copy())
            if len(positions) == r.transfer_steps:
                break

    original = r.m
    vendor = mj.MjModel.from_xml_path(str(GLOVE / "mjcf/left_with_glove.xml"))
    spec = mj.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mj.mj_stateSize(original, spec))
    mj.mj_getState(original, r.initial, state, spec)
    results = {}
    for mode in ("assembled", "vendor_inertia"):
        m = copy.copy(original)
        d = mj.MjData(m)
        if mode == "vendor_inertia":
            for j in range(vendor.njnt):
                joint = m.joint(vendor.joint(j).name).id
                m.dof_armature[m.jnt_dofadr[joint]] = vendor.dof_armature[vendor.jnt_dofadr[j]]
            mj.mj_setConst(m, d)
        mj.mj_setState(m, d, state, spec)
        mj.mj_forward(m, d)
        r.m, r.d = m, d
        y = [d.site_xpos[r.tips[1], 1] * 1000]
        times = [d.time]
        errors = []
        for target, q in zip(r.commands, positions, strict=True):
            r.targets[:] = target
            Coupled.step(r)
            errors.append(np.max(np.abs(q - d.qpos)))
            y.append(d.site_xpos[r.tips[1], 1] * 1000)
            times.append(d.time)
        if mode == "assembled" and max(errors) > 1e-9:
            raise RuntimeError("Control replay did not reproduce the original transfer")
        trace = horizontal(np.array(y), np.array(times))
        progress = np.maximum.accumulate(np.array(y) - y[0])
        if progress[-1] >= 8:
            trace["two_to_eight_mm_ms"] = float(np.diff(np.interp([2, 8], progress, times))[0] * 1000)
        results[mode] = {
            **trace,
            "max_qpos_difference": max(errors),
            "middle_armature": m.dof_armature[r.hand.v][8:12].tolist(),
        }
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?")
    parser.add_argument(
        "--inertia", action="store_true", help="A/B test the first transfer of version 30"
    )
    args = parser.parse_args()
    if bool(args.folder) == args.inertia:
        parser.error("Specify a recording folder or --inertia")
    print(
        json.dumps(
            compare_inertia() if args.inertia else measure(args.folder), indent=2, allow_nan=False
        ),
        flush=True,
    )
