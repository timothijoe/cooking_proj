#!/usr/bin/env python3
"""Drive the real Wuji Hand 2 to a bent pose and HOLD it there.

Two ways to define the bent pose:

1. --from-trajectory FILE: extract the most-bent hand pose from a trajectory
   NPZ (sim reference 'targets' (T,27) or recording 'positions' (T,20)) and
   hold exactly that pose. Most-bent = frame with the maximum summed
   flexion (per finger: MCP-flex/PIP/DIP; thumb: CMC-flex/MCP/IP).
   Optionally --frame N picks a specific frame instead of the max-bend one.

2. Default (no --from-trajectory): bend = measured pose + --amount radians
   on every flexion joint.

Safety model:
- smoothstep ramp from the measured pose over --ramp seconds (default 2.0)
- clamped to official joint limits; conservative MIT gains by default
- Ctrl+C releases to disable immediately (or use --hold to auto-release)
"""

import argparse
import time
from pathlib import Path

import numpy as np

from wuji_sdk import DeviceType, JointCommand, SdkManager, WujiHand2

PUB_HZ = 100

KP = 3.0
KD = 0.05
EFFORT_LIMIT = 1.5  # amps

# Official Hand 2 joint limits (finger-major, rad) for clamping.
HAND_LIMITS = np.array([
    [-1.187, 1.291], [-1.484, 0.698], [-1.047, 1.570], [-1.047, 1.570],  # thumb
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # index
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # middle
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # ring
    [-1.047, 1.570], [-0.698, 0.698], [-1.047, 2.094], [-1.047, 1.570],  # pinky
])


def recv_frame(sub, retries: int = 50, delay: float = 0.1):
    for _ in range(retries):
        frame = sub.recv()
        if frame is not None:
            return frame
        time.sleep(delay)
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sn", default=None,
                        help="device serial; default picks the first WujiHand2 found")
    parser.add_argument("--from-trajectory", type=Path, default=None,
                        help="NPZ to take the bent pose from (sim reference "
                             "'targets' or recording 'positions'); default "
                             "uses the most-bent frame")
    parser.add_argument("--frame", type=int, default=None,
                        help="specific frame index in --from-trajectory "
                             "instead of the most-bent one")
    parser.add_argument("--amount", type=float, default=0.9,
                        help="bend amplitude in rad added to each flexion joint "
                             "(ignored with --from-trajectory)")
    parser.add_argument("--ramp", type=float, default=2.0,
                        help="seconds to reach the bent pose (default 2.0)")
    parser.add_argument("--hold", type=float, default=0.0,
                        help="seconds to stay bent; 0 = hold until Ctrl+C")
    parser.add_argument("--stiff", action="store_true",
                        help="raise kp/effort for a firmer hold")
    parser.add_argument("--dry-run", action="store_true",
                        help="connect, read pose and print the plan; no motion")
    args = parser.parse_args()
    if args.ramp <= 0:
        parser.error("--ramp must be positive")

    # Resolve the target bent pose from a trajectory file if requested.
    traj_bent = None
    if args.from_trajectory is not None:
        with np.load(args.from_trajectory, allow_pickle=False) as data:
            keys = set(data.files)
            if "targets" in keys:
                hand_data = np.asarray(data["targets"], dtype=float)[:, 7:]
            elif "positions" in keys:
                hand_data = np.asarray(data["positions"], dtype=float)
            else:
                raise ValueError(f"{args.from_trajectory} has neither "
                                 f"'targets' nor 'positions'")
        if hand_data.shape[1] != 20:
            raise ValueError(f"expected 20 hand columns, got {hand_data.shape}")
        if args.frame is not None:
            if not 0 <= args.frame < len(hand_data):
                parser.error(f"--frame {args.frame} out of range 0..{len(hand_data)-1}")
            idx = args.frame
        else:
            flex = [j for f in range(5) for j in (f * 4, f * 4 + 2, f * 4 + 3)]
            idx = int(hand_data[:, flex].sum(axis=1).argmax())
        traj_bent = np.clip(hand_data[idx], HAND_LIMITS[:, 0], HAND_LIMITS[:, 1])
        print(f"Bent pose from {args.from_trajectory.name}: "
              f"frame {idx}/{len(hand_data)} (most-bent)"
              + ("" if args.frame is None else " (explicit --frame)"))
        for f, name in enumerate(["thumb", "index", "middle", "ring", "pinky"]):
            vals = [f"{v:.3f}" for v in traj_bent[f * 4:(f + 1) * 4]]
            print(f"  {name:6s}: {vals}")
    elif args.amount <= 0:
        parser.error("--amount must be positive")

    manager = SdkManager.instance()
    devices = manager.scan()
    candidates = ([d for d in devices if d.sn == args.sn]
                  if args.sn
                  else [d for d in devices if d.device_type == DeviceType.WujiHand2])
    if not candidates:
        print("No Wuji Hand 2 found")
        return 1

    hand: WujiHand2 = manager.connect(sn=candidates[0].sn, device_name="bend_hold")
    n_online = hand.online_joints_count().get()
    print(f"Connected: {hand.serial_number} ({n_online} joints online)")
    if n_online != 20:
        print("Expected 20 joints online; aborting.")
        hand.disconnect()
        return 1

    state_sub = hand.joint_states().subscribe()
    frame = recv_frame(state_sub)
    state_sub.close()
    if frame is None or len(frame.joints) != 20:
        print("Could not read current pose; aborting.")
        hand.disconnect()
        return 1
    current = np.asarray([j.position for j in frame.joints], dtype=float)

    if traj_bent is not None:
        target = traj_bent
        print(f"Plan: ramp to trajectory bent pose over {args.ramp:.1f}s, then "
              + ("hold until Ctrl+C" if args.hold == 0 else f"hold {args.hold:.1f}s"))
    else:
        # Bend pose: current pose + amount on every flexion joint.
        # Flexion joints per finger (finger-major layout):
        #   thumb: cmc_flex(0), mcp(2), ip(3)     — abd joints (1) stay
        #   four fingers: mcp_flex(0), pip(2), dip(3) — abd joints (1) stay
        target = current.copy()
        for finger in range(5):
            for joint in (0, 2, 3):
                target[finger * 4 + joint] += args.amount
        target = np.clip(target, HAND_LIMITS[:, 0], HAND_LIMITS[:, 1])

        bend_now = (target - current).min()
        print(f"Plan: bend flexion joints by +{args.amount:.2f} rad "
              f"(clipped travel {bend_now:+.2f}..{(target-current).max():+.2f}), "
              f"ramp {args.ramp:.1f}s, then "
              + ("hold until Ctrl+C" if args.hold == 0 else f"hold {args.hold:.1f}s"))

    if args.dry_run:
        print("Dry run — no motion.")
        hand.disconnect()
        return 0

    kp = 6.0 if args.stiff else KP
    effort = 2.5 if args.stiff else EFFORT_LIMIT
    publisher = None
    try:
        hand.effort_limit().set(effort)
        hand.mit_params().set((kp, KD))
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
        print(f"All motors enabled (kp={kp}, effort={effort}A).")

        publisher = hand.joint_command().publish()
        dt = 1.0 / PUB_HZ

        # Ramp to the bent pose.
        t0 = time.monotonic()
        n = 0
        while True:
            t = time.monotonic() - t0
            if t >= args.ramp:
                break
            s = t / args.ramp
            s_smooth = s * s * (3.0 - 2.0 * s)
            pose = current + (target - current) * s_smooth
            publisher.send([JointCommand(p, 0.0, 0.0) for p in pose])
            n += 1
            wait = (t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        publisher.send([JointCommand(p, 0.0, 0.0) for p in target])
        print(f"At the bent pose ({n + 1} ramp frames). "
              + ("Holding until Ctrl+C..." if args.hold == 0
                 else f"Holding {args.hold:.1f}s..."))

        # Hold the bent pose.
        if args.hold > 0:
            hold_t0 = time.monotonic()
            n = 0
            while time.monotonic() - hold_t0 < args.hold:
                publisher.send([JointCommand(p, 0.0, 0.0) for p in target])
                n += 1
                wait = (hold_t0 + dt * n) - time.monotonic()
                if wait > 0:
                    time.sleep(wait)

        # Report how bent we actually are.
        state_sub = hand.joint_states().subscribe()
        final = recv_frame(state_sub, retries=20)
        state_sub.close()
        if final is not None and len(final.joints) == 20:
            reached = np.asarray([j.position for j in final.joints])
            err = np.abs(reached - target)
            print(f"Bent-pose residual: max {err.max():.3f} rad, mean {err.mean():.3f} rad")
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted — disabling at the bent pose.")
        return 130
    finally:
        if publisher is not None:
            publisher.close()
        hand.disable()
        manager.disconnect_all()
        print("Disabled and disconnected.")


if __name__ == "__main__":
    raise SystemExit(main())
