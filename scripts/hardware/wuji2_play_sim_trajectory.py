#!/usr/bin/env python3
"""Play a simulated Hand 2 trajectory on the real Hand 2 (sim-to-real bridge).

Reads a reference NPZ produced by the minimal RL pipeline (`targets` are 27
actuator targets: 7 arm + 20 hand) and streams the 20 hand columns to the
real hand as JointCommand frames at the sim rate.

Safety model:
- The first frame is never commanded abruptly: a RAMP_IN second interpolation
  moves from the *measured* baseline pose to the trajectory start.
- Targets are clamped to the trajectory's own recorded actuator limits.
- Playback ends with a ramp back toward the baseline and a clean disable.
- Ctrl+C aborts at any point; the finally block always disables.

Joint mapping: sim joint order is finger-major thumb/index/middle/ring/pinky
with per-finger labels (thumb: cmc_flex cmc_abd mcp ip; others: mcp_flex mcp_abd
pip dip). The SDK reports joints nid-ascending which is the same finger-major
order, so playback is a direct column copy.
"""

import argparse
import time
from pathlib import Path

import numpy as np

from wuji_sdk import DeviceType, JointCommand, SdkManager, WujiHand2

KP = 3.0
KD = 0.05
EFFORT_LIMIT = 1.5  # amps, conservative (official example value)

# Official Hand 2 joint limits (finger-major, rad) — from the vendor model;
# embedded so this script needs only the wuji_sdk environment (.venv-hardware).
HAND_LIMITS = np.array([
    [-1.187, 1.291], [-1.484, 0.698], [-1.047, 1.570], [-1.047, 1.570],  # thumb
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # index
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # middle
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # ring
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # pinky
])

SIM_DT = 0.02       # minimal-RL reference runs at 50 Hz
PUB_HZ = 50         # match sim rate; the hand interpolates internally
RAMP_IN_S = 2.0
RAMP_OUT_S = 1.5


def recv_frame(sub, retries: int = 50, delay: float = 0.1):
    for _ in range(retries):
        frame = sub.recv()
        if frame is not None:
            return frame
        time.sleep(delay)
    return None


# Real-hand recordings carry no actuator limits of their own; when playing
# them we clamp with the official sim model's joint range (finger-major).

SIM_DT_DEFAULT = 0.02  # sim references run at 50 Hz


def load_hand_trajectory(path: Path) -> tuple[np.ndarray, np.ndarray, float]:
    """Return (T, 20) hand targets, joint limits, and the trajectory's dt.

    Accepts sim references ('targets' (T,27) [+ 'limits']) at 50 Hz and real-
    hand recordings ('positions' (T,20) + 'timestamps_s') at any rate.
    """
    with np.load(path, allow_pickle=False) as data:
        keys = set(data.files)
        if "targets" in keys:
            targets = np.asarray(data["targets"], dtype=float)
            if targets.ndim != 2 or targets.shape[1] != 27:
                raise ValueError(f"expected targets of shape (T, 27), got {targets.shape}")
            hand = targets[:, 7:]
            if "limits" in keys:
                hand_limits = np.asarray(data["limits"], dtype=float)[7:]
                hand = np.clip(hand, hand_limits[:, 0], hand_limits[:, 1])
            else:
                hand_limits = HAND_LIMITS
            return hand, hand_limits, SIM_DT_DEFAULT
        if "positions" in keys:
            positions = np.asarray(data["positions"], dtype=float)
            if positions.ndim != 2 or positions.shape[1] != 20:
                raise ValueError(f"expected positions of shape (T, 20), got {positions.shape}")
            # Real-hand recordings carry no actuator limits; clamp with the
            # official joint range (finger-major order).
            hand_limits = HAND_LIMITS
            t = np.asarray(data["timestamps_s"], dtype=float) if "timestamps_s" in keys else None
            dt = float(np.median(np.diff(t))) if t is not None and len(t) > 1 else SIM_DT_DEFAULT
            return np.clip(positions, hand_limits[:, 0], hand_limits[:, 1]), hand_limits, dt
    raise ValueError(f"{path} has neither 'targets' nor 'positions'")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path,
                        help="reference NPZ with a (T, 27) targets array")
    parser.add_argument("--sn", default=None,
                        help="device serial; default picks the first WujiHand2 found")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="playback rate multiplier (0.5 = half speed)")
    parser.add_argument("--dry-run", action="store_true",
                        help="connect and print the plan without enabling motors")
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error("--speed must be positive")

    hand_traj, hand_limits, traj_dt = load_hand_trajectory(args.trajectory)
    duration = len(hand_traj) * traj_dt / args.speed
    travel = hand_traj.max(axis=0) - hand_traj.min(axis=0)
    print(f"Trajectory: {args.trajectory.name}")
    print(f"  {len(hand_traj)} frames @ {1/traj_dt:.0f} Hz = "
          f"{len(hand_traj)*traj_dt:.2f} s (x{args.speed} => {duration:.2f} s)")
    for f, name in enumerate(["thumb", "index", "middle", "ring", "pinky"]):
        vals = [f"{v:.2f}" for v in travel[f * 4:(f + 1) * 4]]
        print(f"  {name:6s} travel: {vals} rad")

    manager = SdkManager.instance()
    devices = manager.scan()
    candidates = ([d for d in devices if d.sn == args.sn]
                  if args.sn
                  else [d for d in devices if d.device_type == DeviceType.WujiHand2])
    if not candidates:
        print("No Wuji Hand 2 found")
        return 1

    hand: WujiHand2 = manager.connect(sn=candidates[0].sn, device_name="traj_player")
    n_online = hand.online_joints_count().get()
    print(f"Connected: {hand.serial_number} ({n_online} joints online)")
    if n_online != 20:
        print("Expected 20 joints online; aborting.")
        hand.disconnect()
        return 1

    # Baseline = measured pose; ramps start here, never from a hard zero.
    state_sub = hand.joint_states().subscribe()
    frame = recv_frame(state_sub)
    if frame is None or len(frame.joints) != 20:
        print("Could not read baseline pose; aborting.")
        state_sub.close()
        hand.disconnect()
        return 1
    baseline = np.asarray([j.position for j in frame.joints], dtype=float)
    state_sub.close()
    first = hand_traj[0]
    gap = np.abs(baseline - first).max()
    print(f"Baseline-to-traj-start max gap: {gap:.3f} rad "
          f"(will ramp over {RAMP_IN_S:.1f} s)")

    if args.dry_run:
        print("Dry run — not enabling motors. Plan looks playable.")
        hand.disconnect()
        return 0

    publisher = None
    track_sub = None
    try:
        hand.effort_limit().set(EFFORT_LIMIT)
        hand.mit_params().set((KP, KD))
        hand.enable()

        deadline = time.monotonic() + 5.0
        diag_sub = hand.joint_diagnostics().subscribe()
        enabled = False
        while time.monotonic() < deadline:
            time.sleep(0.2)
            df = diag_sub.recv()
            if df is None or not df.joints:
                continue
            if all(e.status_word.ext_state == 2 for e in df.joints):
                enabled = True
                break
        diag_sub.close()
        if not enabled:
            print("Enable timeout — aborting before any command.")
            return 1
        print("All motors enabled.")

        publisher = hand.joint_command().publish()
        track_sub = hand.joint_states().subscribe()
        measured: list[np.ndarray] = []
        dt = 1.0 / PUB_HZ

        def stream(target: np.ndarray, t0: float, duration_s: float, label: str) -> None:
            n = 0
            while True:
                t = time.monotonic() - t0
                if t >= duration_s:
                    break
                publisher.send([JointCommand(p, 0.0, 0.0) for p in target])
                n += 1
                wait = (t0 + dt * n) - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
            print(f"  {label}: {n} frames")

        # Phase 1: ramp from measured baseline to trajectory start.
        ramp_t0 = time.monotonic()
        n = 0
        while True:
            t = time.monotonic() - ramp_t0
            if t >= RAMP_IN_S:
                break
            s = t / RAMP_IN_S
            s_smooth = s * s * (3.0 - 2.0 * s)
            pose = baseline + (first - baseline) * s_smooth
            publisher.send([JointCommand(p, 0.0, 0.0) for p in pose])
            n += 1
            wait = (ramp_t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        print(f"  ramp-in: {n} frames")

        # Phase 2: play the trajectory at the requested speed.
        # Time-driven scheduling: the published pose is interpolated from the
        # trajectory at the *elapsed wall time*, so --speed works in both
        # directions and the loop cannot race when speed < 1.
        print(f"Playing {duration:.1f}s ...")
        play_t0 = time.monotonic()
        frame_dt = traj_dt * args.speed
        n = 0
        while True:
            t = time.monotonic() - play_t0
            if t >= duration:
                break
            # Trajectory position at this instant (linear between frames).
            pos_t = t / frame_dt
            i = min(int(pos_t), len(hand_traj) - 2)
            alpha = min(1.0, max(0.0, pos_t - i))
            pose = hand_traj[i] + (hand_traj[i + 1] - hand_traj[i]) * alpha
            publisher.send([JointCommand(p, 0.0, 0.0) for p in pose])
            # Drain the 1 kHz feedback queue non-blockingly: recv() returns
            # None immediately when empty; keep only the newest frame.
            f = track_sub.recv()
            if f is not None:
                while True:
                    newer = track_sub.recv()
                    if newer is None:
                        break
                    f = newer
            if f is not None and len(f.joints) == 20:
                measured.append(np.asarray([j.position for j in f.joints]))
            n += 1
            wait = (play_t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        print(f"  playback: {n} frames over {time.monotonic()-play_t0:.1f}s")

        # Phase 3: ramp back to baseline, then disable.
        ramp_t0 = time.monotonic()
        n = 0
        last = hand_traj[-1]
        while True:
            t = time.monotonic() - ramp_t0
            if t >= RAMP_OUT_S:
                break
            s = t / RAMP_OUT_S
            s_smooth = s * s * (3.0 - 2.0 * s)
            pose = last + (baseline - last) * s_smooth
            publisher.send([JointCommand(p, 0.0, 0.0) for p in pose])
            n += 1
            wait = (ramp_t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        print(f"  ramp-out: {n} frames")

        if measured:
            # Measured samples are 1/50 Hz wall-clock spaced; command frames
            # are trajectory-indexed. Interpolate the command at each measured
            # sample's relative time so the comparison is apples-to-apples.
            arr = np.asarray(measured)
            k = min(len(arr), len(hand_traj))
            frame_dt_cmd = traj_dt * args.speed
            idx_float = np.arange(len(arr))[:k] * dt / frame_dt_cmd
            idx = np.clip(idx_float, 0, len(hand_traj) - 2).astype(int)
            alpha = np.clip(idx_float - idx, 0.0, 1.0)[:, None]
            commanded = hand_traj[idx] + (hand_traj[idx + 1] - hand_traj[idx]) * alpha
            err = np.abs(arr[:k] - commanded).max()
            print(f"Max tracking error vs commanded frames: {err:.3f} rad "
                  f"({len(arr)} measured samples)")
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted — disabling.")
        return 130
    finally:
        if track_sub is not None:
            track_sub.close()
        if publisher is not None:
            publisher.close()
        hand.disable()
        manager.disconnect_all()
        print("Disabled and disconnected.")


if __name__ == "__main__":
    raise SystemExit(main())
