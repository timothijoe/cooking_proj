#!/usr/bin/env python3
"""Record Wuji Hand 2 joint poses to NPZ.

Two modes:

Default (read-only): streams `joint_states` at the hand's native 1 kHz rate
with motors disabled. NOTE: with motors disabled the encoders report a frozen
pose on this firmware — passive motion is NOT captured. Use this mode only to
snapshot static poses or verify connectivity.

--passive (teaching mode): enables motors with near-zero stiffness and streams
position targets that continuously follow the measured pose. The hand becomes
compliant (zero-gravity-feeling) and a human can move the fingers freely while
every frame is recorded at the native rate. This is the mode for hand-guided
teaching / donning-style demonstrations.

Output NPZ:

    positions   (T, 20) float64  finger-major thumb/index/middle/ring/pinky,
                               4 joints per finger, radians — nid ascending
    timestamps_s(T,)    float64  host receive time in seconds from record start
    device_ts_us(T,)    int64    device header timestamp
    nids         (20,)  int32    joint node ids in column order
    joint_names  (20,)  str      finger/joint labels matching column order
    sn                     str   device serial number
    rate_hz                float measured average frame rate
    mode                   str   'read-only' or 'passive'
"""

import argparse
import time
from pathlib import Path

import numpy as np

from wuji_sdk import DeviceType, JointCommand, SdkManager, WujiHand2

FINGERS = ["thumb", "index", "middle", "ring", "pinky"]
FINGER_JOINT_LABELS = {
    "thumb": ["cmc_flex", "cmc_abd", "mcp", "ip"],
    "index": ["mcp_flex", "mcp_abd", "pip", "dip"],
    "middle": ["mcp_flex", "mcp_abd", "pip", "dip"],
    "ring": ["mcp_flex", "mcp_abd", "pip", "dip"],
    "pinky": ["mcp_flex", "mcp_abd", "pip", "dip"],
}
JOINT_NAMES = [f"{finger}_{joint}"
               for finger in FINGERS
               for joint in FINGER_JOINT_LABELS[finger]]

# Compliant-mode gains: low kp keeps the hand movable by hand; small kd damps
# oscillation; effort limit caps how hard the motors may ever push.
PASSIVE_KP = 0.15
PASSIVE_KD = 0.01
PASSIVE_EFFORT = 0.8  # amps

FOLLOW_HZ = 100  # target-follow publish rate (well below the 1 kHz feedback)


def recv_full(sub, retries: int = 50, delay: float = 0.1):
    for _ in range(retries):
        f = sub.recv()
        if f is not None and len(f.joints) == 20:
            return f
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


def save(out: Path, positions, device_ts, host_ts, nids, sn, rate,
         dropped: int, mode: str) -> None:
    pos = np.asarray(positions, dtype=np.float64)
    host = np.asarray(host_ts, dtype=np.float64)
    host -= host[0]
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out,
        positions=pos,
        timestamps_s=host,
        device_ts_us=np.asarray(device_ts, dtype=np.int64),
        nids=np.asarray(nids, dtype=np.int32),
        joint_names=np.asarray(JOINT_NAMES),
        sn=sn,
        rate_hz=rate,
        dropped_partial_frames=dropped,
        mode=mode,
    )
    print(f"Saved {len(pos)} frames ({host[-1]:.2f}s, ~{rate:.1f} Hz) -> {out}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.0,
                        help="recording duration in seconds")
    parser.add_argument("--out", type=Path,
                        default=Path("local/data/recordings/wuji2_hand/pose_recording.npz"))
    parser.add_argument("--sn", default=None,
                        help="device serial; default picks the first WujiHand2 found")
    parser.add_argument("--passive", action="store_true",
                        help="enable motors with near-zero stiffness so a human "
                             "can move the fingers while they are recorded")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")

    manager = SdkManager.instance()
    devices = manager.scan()
    candidates = ([d for d in devices if d.sn == args.sn]
                  if args.sn
                  else [d for d in devices if d.device_type == DeviceType.WujiHand2])
    if not candidates:
        print("No Wuji Hand 2 found")
        return 1

    hand: WujiHand2 = manager.connect(sn=candidates[0].sn, device_name="pose_recorder")
    n_online = hand.online_joints_count().get()
    print(f"Connected: {hand.serial_number} ({n_online} joints online)")
    if n_online != 20:
        print("Expected 20 joints online; aborting recording.")
        hand.disconnect()
        return 1

    sub = hand.joint_states().subscribe()
    positions: list[list[float]] = []
    device_ts: list[int] = []
    host_ts: list[float] = []
    last_nids: list[int] = []
    dropped = 0

    follower = None
    if args.passive:
        print(f"Enabling compliant mode (kp={PASSIVE_KP}, kd={PASSIVE_KD}, "
              f"effort={PASSIVE_EFFORT}A) ...")
        if not enable_and_wait(hand, PASSIVE_KP, PASSIVE_KD, PASSIVE_EFFORT):
            print("Enable timeout — aborting.")
            sub.close()
            hand.disconnect()
            return 1
        print("Motors enabled in compliant mode — the hand yields to touch.")

    try:
        follower = hand.joint_command().publish() if args.passive else None
        mode_txt = ("move the fingers by hand NOW" if args.passive
                    else "motors disabled (encoders frozen on this firmware)")
        print(f"Recording {args.seconds:.1f}s — {mode_txt}...")

        follow_dt = 1.0 / FOLLOW_HZ
        next_follow = time.monotonic()
        latest: list[float] | None = None
        t_end = time.monotonic() + args.seconds
        while time.monotonic() < t_end:
            frame = sub.recv()
            if frame is None or len(frame.joints) != 20:
                if frame is not None:
                    dropped += 1
                time.sleep(0.002)
                continue
            row = [j.position for j in frame.joints]
            positions.append(row)
            device_ts.append(frame.header.timestamp_us)
            host_ts.append(time.monotonic())
            last_nids = [j.nid for j in frame.joints]
            if follower is not None:
                latest = row
                now = time.monotonic()
                if now >= next_follow and latest is not None:
                    follower.send([JointCommand(p, 0.0, 0.0) for p in latest])
                    next_follow = now + follow_dt
    except KeyboardInterrupt:
        print("\nInterrupted early — keeping what was recorded.")
    finally:
        if follower is not None:
            follower.close()
        sub.close()
        if args.passive:
            hand.disable()
        hand.disconnect()
        manager.disconnect_all()

    if not positions:
        print("No frames captured.")
        return 1

    rate = ((len(positions) - 1)
            / (host_ts[-1] - host_ts[0])) if len(positions) > 1 else float("nan")
    save(args.out, positions, device_ts, host_ts, last_nids,
         hand.serial_number, rate, dropped,
         "passive" if args.passive else "read-only")
    print(f"Column order (nid ascending): {[int(n) for n in last_nids]}")
    if dropped:
        print(f"Note: {dropped} partial frames skipped (online joints != 20).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
