#!/usr/bin/env python3
"""Replay a Hand 2 trajectory inside MuJoCo (interactive viewer or MP4).

Works with either source:
- Sim references (`targets` (T, 27): 7 arm + 20 hand) — e.g.
  local/outputs/potato/wuji2_minimal_rl/reference.npz
- Real-hand recordings (`positions` (T, 20)) — e.g. files written by
  scripts/hardware/wuji2_record_pose.py (any rate; timestamps are honoured)

The hand is driven with the same official-model position actuators used by
the simulation skill, so the replay shows physically settled poses.

Usage:
  # interactive window (needs a display / MUJOCO_GL)
  .venv/bin/python scripts/simulation/view_wuji2_replay.py reference.npz

  # headless MP4 export
  MUJOCO_GL=egl .venv/bin/python scripts/simulation/view_wuji2_replay.py \
      reference.npz --video replay.mp4

  # slow motion / loop
  .venv/bin/python scripts/simulation/view_wuji2_replay.py reference.npz --speed 0.3 --loop
"""
import argparse
from pathlib import Path

import numpy as np

from twin_sim.wuji2 import Wuji2Simulation


def load_trajectory(path: Path) -> tuple[np.ndarray, float]:
    """Return (T, 20) hand targets and the nominal frame dt."""
    with np.load(path, allow_pickle=False) as data:
        keys = set(data.files)
        if "targets" in keys:
            targets = np.asarray(data["targets"], dtype=float)
            if targets.shape[1] != 27:
                raise ValueError(f"expected targets (T, 27), got {targets.shape}")
            hand = targets[:, 7:]
            # Sim references always run at the 50 Hz control period.
            return hand, 0.02
        if "positions" in keys:
            positions = np.asarray(data["positions"], dtype=float)
            if positions.shape[1] != 20:
                raise ValueError(f"expected positions (T, 20), got {positions.shape}")
            t = np.asarray(data["timestamps_s"], dtype=float)
            dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.02
            return positions, dt
    raise ValueError(f"{path} has neither 'targets' nor 'positions'")


def clamp_to_limits(sim: Wuji2Simulation, hand: np.ndarray) -> np.ndarray:
    return np.clip(hand, sim.limits[:, 0], sim.limits[:, 1])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path,
                        help="NPZ with 'targets' (T,27) sim reference or "
                             "'positions' (T,20) real-hand recording")
    parser.add_argument("--video", type=Path, default=None,
                        help="write an MP4 instead of opening the viewer")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="playback rate (0.3 = slow motion)")
    parser.add_argument("--loop", action="store_true",
                        help="loop until closed (viewer mode only)")
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error("--speed must be positive")

    hand, dt = load_trajectory(args.trajectory)
    sim = Wuji2Simulation()
    hand = clamp_to_limits(sim, hand)
    duration = len(hand) * dt / args.speed
    print(f"Replaying {args.trajectory.name}: {len(hand)} frames "
          f"@ {1/dt:.0f} Hz = {duration:.2f}s (x{args.speed})")

    if args.video:
        import mujoco
        import imageio.v2 as imageio
        model = sim.model
        model.vis.global_.offwidth = 800
        model.vis.global_.offheight = 608
        renderer = mujoco.Renderer(model, width=800, height=608)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0, 0, 0.05]
        cam.distance, cam.azimuth, cam.elevation = 0.45, 135, -20
        writer = imageio.get_writer(str(args.video), fps=25)
        try:
            sim.reset()
            sim.command(hand[0])
            every = max(1, round(dt * 25 / args.speed))  # capture ~25 fps
            for i in range(len(hand)):
                sim.command(hand[i])
                sim.step(dt)
                if i % every == 0 or i == len(hand) - 1:
                    renderer.update_scene(sim.data, camera=cam)
                    writer.append_data(renderer.render())
            print(f"Video saved -> {args.video}")
        finally:
            writer.close()
            renderer.close()
        return 0

    # Interactive viewer: drive the hand from a background thread so the GUI
    # stays responsive; playback state is read through a small closure.
    import threading
    import mujoco
    from mujoco import viewer

    state = {"index": 0}

    def player():
        frame_dt = dt / args.speed
        next_t = __import__("time").monotonic()
        while not closing.is_set():
            i = state["index"]
            if i >= len(hand):
                if args.loop:
                    state["index"] = 0
                    continue
                break
            sim.command(hand[i])
            sim.step(frame_dt)
            state["index"] += 1
            next_t += frame_dt
            wait = next_t - __import__("time").monotonic()
            if wait > 0:
                __import__("time").sleep(wait)

    closing = threading.Event()
    sim.reset()
    sim.command(hand[0])
    thread = threading.Thread(target=player, daemon=True)
    thread.start()
    viewer.launch(model=sim.model, data=sim.data)
    closing.set()
    thread.join(timeout=1.0)
    print(f"Playback reached frame {state['index']}/{len(hand)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
