#!/usr/bin/env python3
"""Reset the real Wuji Hand 2 to the open-hand pose from any current pose.

Purpose: a fast, predictable recovery action. When an experiment leaves the
hand in a bad pose, run this to return to "fingers open, thumb clear".

The open pose follows the simulation's rest convention (all joints 0 = fully
open in the official Hand 2 model), with a small comfortable offset for the
thumb so it rests beside the palm rather than stretched flat.

Safety model:
- Reads the *measured* pose first; ramps from there to open over --ramp
  seconds (smoothstep, continuous velocity).
- Conservative MIT gains and effort limit by default; --stiff raises them for
  cases where the hand must push against a disturbance to open.
- Holding the pose is optional: --hold keeps motors enabled N seconds after
  arrival, otherwise the hand disables immediately at the open pose.
- Ctrl+C aborts the ramp; the finally block ramps is skipped and motors are
  disabled right away.
"""

import argparse
import time

import numpy as np

from wuji_sdk import DeviceType, JointCommand, SdkManager, WujiHand2

PUB_HZ = 100

# All zeros = fully open in the official Hand 2 model. The small thumb offsets
# keep the thumb relaxed beside the palm instead of maximally stretched.
OPEN_POSE = np.zeros(20)
OPEN_POSE[0] = 0.10   # thumb cmc_flex: slight natural curl
OPEN_POSE[1] = 0.00   # thumb cmc_abd

KP_DEFAULT = 3.0
KD_DEFAULT = 0.05
EFFORT_LIMIT_DEFAULT = 1.5  # amps


def recv_frame(sub, retries: int = 50, delay: float = 0.1):
    for _ in range(retries):
        frame = sub.recv()
        if frame is not None:
            return frame
        time.sleep(delay)
    return None


def enable_and_wait(hand: WujiHand2, kp: float, kd: float, effort: float) -> bool:
    hand.effort_limit().set(effort)
    hand.mit_params().set((kp, kd))
    hand.enable()
    deadline = time.monotonic() + 5.0
    diag_sub = hand.joint_diagnostics().subscribe()
    try:
        while time.monotonic() < deadline:
            time.sleep(0.2)
            df = diag_sub.recv()
            if df is None or not df.joints:
                continue
            if all(e.status_word.ext_state == 2 for e in df.joints):
                return True
    finally:
        diag_sub.close()
    return False


def ramp_to(publisher, start: np.ndarray, target: np.ndarray,
            duration_s: float, label: str) -> None:
    dt = 1.0 / PUB_HZ
    t0 = time.monotonic()
    n = 0
    while True:
        t = time.monotonic() - t0
        if t >= duration_s:
            break
        s = t / duration_s
        s_smooth = s * s * (3.0 - 2.0 * s)
        pose = start + (target - start) * s_smooth
        publisher.send([JointCommand(p, 0.0, 0.0) for p in pose])
        n += 1
        wait = (t0 + dt * n) - time.monotonic()
        if wait > 0:
            time.sleep(wait)
    # Command the exact target once so the last frame is not slightly short.
    publisher.send([JointCommand(p, 0.0, 0.0) for p in target])
    print(f"  {label}: {n + 1} frames over {duration_s:.2f}s")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sn", default=None,
                        help="device serial; default picks the first WujiHand2 found")
    parser.add_argument("--ramp", type=float, default=1.0,
                        help="seconds from current pose to open (default 1.0)")
    parser.add_argument("--hold", type=float, default=0.0,
                        help="seconds to stay enabled at the open pose (default 0)")
    parser.add_argument("--stiff", action="store_true",
                        help="raise kp/effort for pushing against a disturbance")
    parser.add_argument("--dry-run", action="store_true",
                        help="connect, read pose and print the plan; no motion")
    args = parser.parse_args()
    if args.ramp <= 0:
        parser.error("--ramp must be positive")

    manager = SdkManager.instance()
    devices = manager.scan()
    candidates = ([d for d in devices if d.sn == args.sn]
                  if args.sn
                  else [d for d in devices if d.device_type == DeviceType.WujiHand2])
    if not candidates:
        print("No Wuji Hand 2 found")
        return 1

    hand: WujiHand2 = manager.connect(sn=candidates[0].sn, device_name="reset_open")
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
    gap = np.abs(current - OPEN_POSE).max()
    print(f"Current pose max gap to open: {gap:.3f} rad")

    if args.dry_run:
        print("Dry run — no motion. Would ramp to open over "
              f"{args.ramp:.1f}s and {'hold %.1fs' % args.hold if args.hold else 'disable'}.")
        hand.disconnect()
        return 0

    kp = 6.0 if args.stiff else KP_DEFAULT
    effort = 2.5 if args.stiff else EFFORT_LIMIT_DEFAULT
    publisher = None
    try:
        if not enable_and_wait(hand, kp, KD_DEFAULT, effort):
            print("Enable timeout — aborting before any command.")
            return 1
        print(f"All motors enabled (kp={kp}, effort={effort}A).")

        publisher = hand.joint_command().publish()
        ramp_to(publisher, current, OPEN_POSE, args.ramp, "ramp to open")

        if args.hold > 0:
            print(f"Holding open pose for {args.hold:.1f}s ...")
            t0 = time.monotonic()
            n = 0
            while time.monotonic() - t0 < args.hold:
                publisher.send([JointCommand(p, 0.0, 0.0) for p in OPEN_POSE])
                n += 1
                wait = (t0 + 0.01 * n) - time.monotonic()
                if wait > 0:
                    time.sleep(wait)

        # Report final error at the open pose.
        state_sub = hand.joint_states().subscribe()
        final = recv_frame(state_sub, retries=20)
        state_sub.close()
        if final is not None and len(final.joints) == 20:
            err = np.abs(np.asarray([j.position for j in final.joints]) - OPEN_POSE)
            print(f"Open-pose residual error: max {err.max():.3f} rad, mean {err.mean():.3f} rad")
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted — disabling immediately.")
        return 130
    finally:
        if publisher is not None:
            publisher.close()
        hand.disable()
        manager.disconnect_all()
        print("Disabled and disconnected. Hand is at (or near) the open pose.")


if __name__ == "__main__":
    raise SystemExit(main())
