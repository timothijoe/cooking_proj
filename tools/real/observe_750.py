"""Read only. Output to a local pipe, no SDK arm link and no ROS data publisher."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import sys
import time
import threading

from cooking.assets import PROJECT
from cooking.real.resources import require_hardware, w
from cooking.sim2real.feedback import arm_frames, hand_angles


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seconds", type=float, required=True)
    cli.add_argument("--arm-topic", action="append", help="Repeat for separate A/B feedback streams")
    cli.add_argument("--left-sn", help="Optional Wuji 1 identifier, only if connected")
    cli.add_argument("--rt-stdin", action="store_true")
    cli.add_argument("--right-sn", default="WH2KA01261023004")
    args = cli.parse_args()
    if not 0 < args.seconds <= 3600:
        cli.error("Specify a bounded observation duration")
    require_hardware()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    sdk = PROJECT / "vendor/essential/teleop/tianji_v0408/readwait"
    manifest = json.loads((sdk / "manifest.json").read_text())
    if manifest["version"] != "00040800" or any(hashlib.sha256((sdk/n).read_bytes()).hexdigest() != h
                                                for n, h in manifest["files"].items()):
        raise RuntimeError("750 SDK installation mismatch")
    lock = threading.Lock()

    def send(entry):
        with lock:
            print(json.dumps(entry, allow_nan=False, separators=(',', ':')), flush=True)

    if args.rt_stdin:
        from tools.real.rt750_in import Peer, sdk_layout, stream_rt
        peer = Peer()
        layout = sdk_layout(sdk)

        def read_peer():
            for seq, ts, a, b in stream_rt(sys.stdin.buffer, layout):
                verified = peer.add("rt", seq, ts, b, a)
                if verified:
                    send(verified)

        thread = threading.Thread(target=read_peer, daemon=True)
        thread.start()

    def arm(msg):
        try:
            for row in arm_frames(json.loads(msg.data)):
                send(row)
                if args.rt_stdin and row[0] == "B":
                    verified = peer.add("ros", row[2], row[1], row[3])
                    if verified:
                        send(verified)
        except (KeyError, ValueError, TypeError) as error:
            print("bad arm frame", error, file=sys.stderr)

    def observe(side, sn, expected, stack):
        devices = [item for item in scanned if item.sn == sn and str(item.handedness).lower() == side]
        if len(devices) != 1:
            print(side, "unavailable", file=sys.stderr)
            return
        hand = manager.connect(address=devices[0].address, device_name=f"visual_observer_{side}",
                               options=w.ConnectOptions(enable_bridge=False, auto_time_sync_interval_ms=None))
        stack.callback(hand.disconnect)
        if not isinstance(hand, expected) or hand.serial_number != sn:
            raise RuntimeError(f"Unexpected {side} hand")
        mapping = w.WujiHand2.nid_to_joint_index if side == "right" else None

        def receive(frame):
            stamp = time.time_ns()
            try:
                q = hand_angles(side, frame, mapping)
                send((side, stamp, int(frame.header.seq), q))
            except (ValueError, TypeError, KeyError) as error:
                print("bad hand frame", error, file=sys.stderr)

        sub = hand.joint_states().subscribe_with_callback(receive, lambda e: print(e, file=sys.stderr))
        stack.callback(sub.close)
        print(side, "joint_states subscribed", file=sys.stderr)

    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("workcell_feedback_observer", enable_rosout=False,
                                 start_parameter_services=False, enable_logger_service=False)
        stack.callback(node.destroy_node)
        for topic in dict.fromkeys(args.arm_topic or ["/tj/info/sdk_feedback"]):
            node.create_subscription(String, topic, arm, qos_profile_sensor_data)
        manager = w.SdkManager.instance()
        scanned = manager.scan()
        for side, sn, cls in (("right", args.right_sn, w.WujiHand2), ("left", args.left_sn, w.WujiHand)):
            if sn:
                try:
                    observe(side, sn, cls, stack)
                except Exception as error:
                    print(side, error, file=sys.stderr)
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        if args.rt_stdin:
            thread.join(timeout=10)
            print("Matched A frames", peer.matched, file=sys.stderr)


if __name__ == "__main__":
    main()
