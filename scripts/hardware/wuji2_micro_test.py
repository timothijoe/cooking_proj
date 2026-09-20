#!/usr/bin/env python3
"""Micro-motion test for Wuji Hand 2.

Reads the current pose, enables motors with conservative MIT gains, holds
the current pose softly, then bends the index finger PIP joint by a small
ramped offset and back. Disables motors in `finally`.
"""

import sys
import time

from wuji_sdk import DeviceType, JointCommand, SdkManager, WujiHand2

TOTAL_JOINTS = 20
PUB_HZ = 100

# Conservative gains from the official example; small effort limit.
KP = 3.0
KD = 0.05
EFFORT_LIMIT = 1.5  # amps

# Thumb side-to-side wiggle: joint 1 of the thumb (abduction direction).
WIGGLE_JOINT = 0 * 4 + 1
BOTH_DIRS = True       # sweep from -AMP to +AMP around the baseline pose
AMP_RAD = 0.25         # sweep amplitude each side — clearly visible
CYCLES = 4             # number of left-right cycles
RAMP_S = 1.2           # seconds to reach one side
HOLD_S = 0.2           # seconds to pause at each end of the sweep


def recv_frame(sub, retries: int = 50, delay: float = 0.1):
    for _ in range(retries):
        frame = sub.recv()
        if frame is not None:
            return frame
        time.sleep(delay)
    return None


def main() -> int:
    manager = SdkManager.instance()
    devices = manager.scan()
    hand_devices = [d for d in devices if d.device_type == DeviceType.WujiHand2]
    if not hand_devices:
        print("No Wuji Hand 2 found")
        return 1

    hand: WujiHand2 = manager.connect(
        sn=hand_devices[0].sn, device_name="micro_test"
    )
    n_online = hand.online_joints_count().get()
    print(f"Connected: {hand.serial_number} ({n_online} joints online)")
    if n_online != TOTAL_JOINTS:
        print(f"Expected {TOTAL_JOINTS} joints online, aborting.")
        hand.disconnect()
        return 1

    # Baseline = measured pose right now (never command zero blindly).
    state_sub = hand.joint_states().subscribe()
    frame = recv_frame(state_sub)
    if frame is None:
        print("No joint_states frame received, aborting.")
        state_sub.close()
        hand.disconnect()
        return 1
    baseline = [j.position for j in frame.joints]
    state_sub.close()
    print("Baseline pose (rad):")
    for fi, name in enumerate(["thumb", "index", "middle", "ring", "pinky"]):
        vals = [f"{v:+.3f}" for v in baseline[fi * 4:(fi + 1) * 4]]
        print(f"  {name:6s}: {vals}")

    publisher = None
    try:
        hand.effort_limit().set(EFFORT_LIMIT)
        hand.mit_params().set((KP, KD))
        hand.enable()

        # Wait until all motors report Enabled (ext_state == 2).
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
        # Track measured motion during the wiggle to verify tracking.
        track_sub = hand.joint_states().subscribe()
        measured: list[tuple[float, float]] = []  # (t, index_PIP position)
        dt = 1.0 / PUB_HZ
        t0 = time.monotonic()

        def send_pose(offsets_rad: dict[int, float]) -> None:
            cmds = [
                JointCommand(pos + offsets_rad.get(i, 0.0), 0.0, 0.0)
                for i, pos in enumerate(baseline)
            ]
            publisher.send(cmds)

        # Phase 1: hold baseline softly for 1 s.
        n = 0
        while time.monotonic() - t0 < 1.0:
            send_pose({})
            n += 1
            wait = (t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        print("Holding baseline.")

        # Phase 2: sweep the thumb side to side CYCLES times, smoothstep-shaped.
        phase_t0 = time.monotonic()
        cycle_s = 2.0 * (RAMP_S + HOLD_S)
        total_phase = CYCLES * cycle_s
        n = 0
        while True:
            t = time.monotonic() - phase_t0
            if t >= total_phase:
                break
            tc = t % cycle_s
            # 0 .. 1 .. 0 .. -1 .. 0 triangle over the cycle, then mirrored
            # by BOTH_DIRS sign. Start at center, sweep +side, back, -side, back.
            half = cycle_s / 2.0
            th = tc % half
            seg = RAMP_S + HOLD_S
            if th < RAMP_S:
                s = th / RAMP_S
            else:
                s = 1.0 - (th - RAMP_S) / HOLD_S if HOLD_S > 0 else 1.0
                s = max(0.0, s)
            if tc >= half:
                s = -s
            # smoothstep to keep velocity continuous
            s_smooth = s * s * (3.0 - 2.0 * s)
            offset = AMP_RAD * s_smooth if BOTH_DIRS else AMP_RAD * max(0.0, s_smooth)
            send_pose({WIGGLE_JOINT: offset})
            f = track_sub.recv()
            if f is not None:
                measured.append((t, f.joints[WIGGLE_JOINT].position - baseline[WIGGLE_JOINT]))
            n += 1
            wait = (phase_t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        print(f"Swept thumb joint {WIGGLE_JOINT % 4} +/-{AMP_RAD:.2f} rad x{CYCLES} ({n} frames).")
        if measured:
            peak = max(m for _, m in measured)
            trough = min(m for _, m in measured)
            print(f"Measured thumb travel: {trough:+.4f} .. {peak:+.4f} rad "
                  f"(commanded +/-{AMP_RAD:.2f}, {len(measured)} samples)")
        track_sub.close()

        # Phase 3: settle at baseline for 0.5 s.
        settle_t0 = time.monotonic()
        n = 0
        while time.monotonic() - settle_t0 < 0.5:
            send_pose({})
            n += 1
            wait = (settle_t0 + dt * n) - time.monotonic()
            if wait > 0:
                time.sleep(wait)

        # Report final measured pose.
        state_sub = hand.joint_states().subscribe()
        final = recv_frame(state_sub, retries=20)
        if final is not None:
            delta = final.joints[WIGGLE_JOINT].position - baseline[WIGGLE_JOINT]
            print(f"Wiggle joint delta at end: {delta:+.4f} rad (target back to 0)")
        state_sub.close()
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 130
    finally:
        if publisher is not None:
            publisher.close()
        hand.disable()
        manager.disconnect_all()
        print("Disabled and disconnected.")


if __name__ == "__main__":
    sys.exit(main())
