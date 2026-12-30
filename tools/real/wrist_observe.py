"""Read a short snapshot of B-arm feedback from an already running local receiver."""
import json
import os
import time

from cooking.real.resources import recording, require_hardware
from cooking.real.arm_response import feedback_snapshot

def main():
    require_hardware()
    if os.environ.get('ROS_DOMAIN_ID') != '117' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise SystemExit('仅允许本机 ROS 域 117')
    import rclpy
    from std_msgs.msg import String

    rows = []

    def receive(msg):
        fb = json.loads(msg.data)
        if (fb.get('schema') != 'omi-sdk04-feedback-v1' or fb.get('arm') != 'B'
                or not fb.get('valid') or not 0 <= time.time_ns()-fb['host_ns'] < 150_000_000):
            return
        if not rows or fb['rt_frame'] > rows[-1]['rt_frame']:
            rows.append(feedback_snapshot(fb))

    rclpy.init(args=[])
    node = rclpy.create_node('wrist_passive_observer', enable_rosout=False,
                             start_parameter_services=False)
    try:
        node.create_subscription(String, '/tj/info/sdk_feedback', receive, 1)
        end = time.monotonic()+6.
        while time.monotonic() < end and len(rows) < 200:
            rclpy.spin_once(node, timeout_sec=.03)
        if not rows:
            raise SystemExit('6 秒内未收到有效右臂反馈')
        path = recording(f"passive_B_{rows[0]['host_ns']}.json")
        path.write_text(json.dumps(rows))
        print(len(rows), 'frames', path)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
