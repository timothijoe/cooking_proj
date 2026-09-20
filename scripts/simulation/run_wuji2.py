#!/usr/bin/env python3
"""Official Wuji Hand 2 preview and finite-force joint demo; no hardware SDK."""

import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from twin_sim.wuji2 import ASSET_COMMIT, Wuji2Simulation, demo_target, model_path


def configure_camera(camera, simulation):
    camera.lookat[:] = simulation.data.site_xpos[simulation.tip_ids].mean(axis=0) * .65
    camera.distance = .42
    camera.azimuth = -90
    camera.elevation = -15


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--revision", choices=("beta1", "beta2"), default="beta2")
    parser.add_argument("--with-mount", action="store_true")
    parser.add_argument("--view", action="store_true", help="real-time MuJoCo viewer; close to exit")
    parser.add_argument("--duration-s", type=float, default=4., help="headless simulation duration")
    parser.add_argument("--hold", action="store_true", help="hold the open pose instead of the joint demo")
    parser.add_argument("--report", type=Path)
    parser.add_argument("--snapshot", type=Path, help="render a PNG after headless execution")
    args = parser.parse_args()
    if not np.isfinite(args.duration_s) or args.duration_s <= 0:
        parser.error("--duration-s must be positive and finite")
    sim = Wuji2Simulation(args.side, args.revision, with_mount=args.with_mount)
    peak_error = peak_load = peak_force = 0.

    def advance():
        nonlocal peak_error, peak_load, peak_force
        sim.command(np.zeros(20) if args.hold else demo_target(sim.data.time))
        sim.step()
        obs = sim.observation()
        peak_error = max(peak_error, float(np.max(np.abs(obs["position_rad"] - obs["target_rad"]))))
        peak_force = max(peak_force, float(np.max(np.abs(obs["actuator_force_nm"]))))
        if sim.revision == "beta2":
            peak_load = max(peak_load, float(np.max(obs["fingertip_normal_load_n"])))

    if args.view:
        from mujoco import viewer as mujoco_viewer
        with mujoco_viewer.launch_passive(sim.model, sim.data) as viewer:
            configure_camera(viewer.cam, sim)
            viewer.opt.geomgroup[2] = 0  # hide collision overlay, retain physics
            while viewer.is_running():
                start = time.monotonic()
                advance()
                viewer.sync()
                time.sleep(max(0., .02 - (time.monotonic() - start)))
    else:
        for _ in range(int(np.ceil(args.duration_s / .02))):
            advance()
    if args.snapshot:
        from PIL import Image
        camera = mujoco.MjvCamera()
        configure_camera(camera, sim)
        options = mujoco.MjvOption()
        options.geomgroup[2] = 0
        with mujoco.Renderer(sim.model, height=480, width=640) as renderer:
            renderer.update_scene(sim.data, camera, scene_option=options)
            args.snapshot.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(renderer.render()).save(args.snapshot)
    report = {
        "side": args.side, "revision": args.revision, "with_mount": args.with_mount,
        "source_commit_expected": ASSET_COMMIT,
        "model": str(model_path(args.side, args.revision, with_mount=args.with_mount)),
        "simulated_time_s": float(sim.data.time), "joint_count": sim.model.nu,
        "joint_names": sim.names, "peak_tracking_error_rad": peak_error,
        "peak_actuator_force_nm": peak_force, "peak_fingertip_load_n": peak_load if sim.revision == "beta2" else None,
        "finite": bool(np.isfinite(sim.data.qpos).all()),
        "mujoco_warnings": sim.data.warning.number.tolist(),
        "scope": "hand-only joint demo; no regrasp policy or hardware control",
    }
    print(json.dumps(report, indent=2))
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
