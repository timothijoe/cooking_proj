"""Right B wrist only. No hand session, jog, finger commands or policy publisher."""
import argparse
import json
import signal
import time

import numpy as np

from .gamepad import wait_receiver_match
from .gamepad_control import BTN_TR, Mapping
from .linux_gamepad import LinuxGamepad
from .receiver_preflight import inspect_receiver
from .resources import require_hardware
from .wrist_level import (CONTINUOUS_DOWN_MM, CONTINUOUS_DRIFT_MM, DEFAULT_DRIFT_MM,
                          DROP_WINDOW_S, MAX_TILT_DEG, RAPID_DROP_MM,
                          TIMEOUT_S, TOLERANCE_DEG, level, level_blocker)
from .wuji_combo import R3
from .xbox_hand_step import LevelGate

TOPIC = '/omi/xbox0408/frames_v1'
FEEDBACK = '/tj/info/sdk_feedback'


class FeedbackReader:
    """Wait for a subscription callback, never return the previous poll's cache."""
    def __init__(self):
        self.latest = None

    def receive(self, msg):
        self.latest = time.monotonic(), json.loads(msg.data)

    def read(self, spin, *, timeout=.03, clock=time.monotonic):
        previous = self.latest
        deadline = clock() + timeout
        while self.latest is previous:
            remaining = deadline - clock()
            if remaining <= 0:
                raise RuntimeError(f'等待右臂新反馈超时（{timeout*1000:g} ms）')
            # A ROS executor wakeup need not invoke this subscription.
            spin(remaining)
        if clock() >= deadline:
            raise RuntimeError(f'右臂反馈回调超时（{timeout*1000:g} ms）')
        return self.latest


def validate(fb):
    if (fb.get('arm') != 'B' or fb.get('controller_state') != dict(cur=2, cmd=2, err=0)
            or fb.get('schema') != 'omi-sdk04-feedback-v1'):
        raise RuntimeError('未确认 B 臂处于无故障关节阻抗模式')
    angle, _ = level(fb, [0, 1, 0])
    reason = level_blocker(angle, fb['tcp_pose'][1][0] > 0)
    if reason:
        raise RuntimeError(reason)
    return angle


class Trial:
    """One short velocity request. Limits apply to the sender, not the arm."""
    def __init__(self):
        self.first = self.stop = self.pose = None
        self.count = 0

    def step(self, fb, angle, now, data, state):
        pose = np.asarray(fb['tcp_pose'], float)
        if self.pose is None:
            self.pose, self.initial = pose.copy(), angle
        drift = np.linalg.norm(pose[:3, 3] - self.pose[:3, 3])
        delta = pose[:3, :3] @ self.pose[:3, :3].T
        rotated = np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2, -1., 1.)))
        if drift >= DEFAULT_DRIFT_MM or angle > self.initial + .05:
            raise RuntimeError(f'试调异常，倾角 {angle:.3f}°，法兰漂移 {drift:.3f} mm')
        if self.stop is None:
            if (state == 'settle' or rotated >= .25 or self.initial-angle >= .25
                    or self.count >= 10 or (self.first is not None and now-self.first >= 1.)):
                self.stop = now
            elif any(data):
                if self.first is None:
                    self.first = now
                self.count += 1
                # 10 Hz velocity receiver. No translational correction for this trial.
                r = np.asarray(data[3:], float)
                norm = np.linalg.norm(r)
                if not 0 < norm < .051:
                    raise RuntimeError('试调旋转指令异常')
                return [0.]*3 + (r * min(1., .025/norm)).tolist()
        return [0.]*6


def run(pad, sample, send, ok, *, clock=time.monotonic, sleep=time.sleep, trial=False):
    gate = LevelGate(level_only=True, continuous=not trial)
    pulse = Trial() if trial else None
    mapping = Mapping()
    last = last_frame = None
    peak_drift = 0.
    while ok():
        now = clock()
        if last is not None and now - last >= .25:
            raise RuntimeError('调平循环超时')
        last = now
        feedback = sample()
        # Include any release that happened while waiting for the callback.
        if not pad.poll() or not {BTN_TR, R3}.issubset(pad.button_map):
            raise RuntimeError('手柄断开或缺少 RB、R3')
        fb = gate.sample(feedback, clock())
        frame = fb['rt_frame']
        if type(frame) is not int or frame <= 0 or (last_frame is not None and frame <= last_frame):
            raise RuntimeError(f'右臂反馈帧未递增（上一帧 {last_frame}，当前帧 {frame}）')
        angle = validate(fb)
        if last_frame is None:
            print(f'B 臂当前倾角 {angle:.3f}°，先全部松键并回中。', flush=True)
        if pulse and pulse.pose is None and angle <= TOLERANCE_DEG:
            raise RuntimeError('已在调平容差内，无需试调')
        last_frame = frame
        before = gate.state
        checking = pulse is not None and pulse.stop is not None
        data = [0.]*6 if checking else gate.tick(pad, mapping, True, feedback, clock())
        # No fall-through to a selector or hand session, including after lock.
        if gate.state != 'level':
            data = [0.] * 6
        if pulse and gate.state in ('level', 'settle'):
            data = pulse.step(fb, angle, clock(), data, gate.state)
        send(data)
        if pulse and pulse.stop is not None:
            if not checking:
                print('试调已请求停止，请松开 RB 和 R3，摇杆回中。', flush=True)
            elif now - pulse.stop >= .6:
                drift = np.linalg.norm(np.asarray(fb['tcp_pose'])[:3, 3] - pulse.pose[:3, 3])
                print(f'试调复核，倾角 {pulse.initial:.3f}° → {angle:.3f}°，'
                      f'法兰中心漂移 {drift:.3f} mm。程序退出。', flush=True)
                return
        if not trial and gate.origin is not None:
            drift = np.linalg.norm(np.asarray(fb['tcp_pose'])[:3, 3] - gate.origin)
            peak_drift = max(peak_drift, drift)
            if gate.state == 'locked':
                print(f'单次调平完成，倾角 {gate.task.initial:.3f}° → {angle:.3f}°，'
                      f'法兰中心漂移 {drift:.3f} mm，采样最大值 {peak_drift:.3f} mm。', flush=True)
                return
            # The shared gate can re-arm in other modes. Finish this run after one hold.
            if before == 'settle' and gate.state == 'ready':
                raise RuntimeError(f'复核倾角 {angle:.3f}° 超出容差，本次结束，不再启动。')
        if gate.state == 'stopped' or (before == 'level' and gate.state == 'reset'):
            raise RuntimeError('调平中止，松开全部按键。')
        if before != gate.state and gate.state in ('ready', 'armed', 'reset'):
            print({'ready': 'ready  单独按住 RB', 'armed': 'armed  保持 RB，按住 R3',
                   'reset': 'reset  松开全部按键，摇杆回中'}[gate.state], flush=True)
        sleep(max(0., .1 - (clock() - now)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--trial', action='store_true', help='仅一次小幅试调')
    trial = parser.parse_args().trial
    require_hardware()
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    route = inspect_receiver(TOPIC, require_connected=True, expected_manual_rate=10.,
                             expected_limits=(100., .25))
    ros.init(signal_handler_options=SignalHandlerOptions.NO)
    pad = LinuxGamepad()
    node = pub = None
    reader = FeedbackReader()
    moving = False

    def spin(timeout):
        ros.spin_once(node, timeout_sec=timeout)

    def sample():
        feedback = reader.read(spin)
        if (node.count_publishers(FEEDBACK) != 1 or node.count_publishers(TOPIC) != 1
                or node.count_publishers(route['policy_topic']) or pub.get_subscription_count() != 1):
            raise RuntimeError('反馈或指令通道不唯一，或有策略发布者')
        return feedback

    def send(data):
        nonlocal moving
        msg = Float64MultiArray(data=data)
        msg.layout.dim = [MultiArrayDimension(label='xbox:base', size=6, stride=6)]
        if any(data):
            moving = True
        pub.publish(msg)
        moving = any(data)

    try:
        node = ros.create_node('right_wrist_level_only')
        node.create_subscription(String, FEEDBACK, reader.receive, 1)
        pub = node.create_publisher(Float64MultiArray, TOPIC, 1)
        wait_receiver_match(ros, node, pub, TOPIC)
        initial = reader.read(spin, timeout=4.)
        angle = validate(LevelGate.sample(initial, time.monotonic()))
        print(f'仅 B 臂，当前 {angle:.3f}°，上限 {MAX_TILT_DEG:g}°。假设基座 +Y 朝上。不会连接灵巧手。')
        if trial:
            print('单次试调，名义最多 0.25°，不保证真机实际转角。')
        else:
            print(f'单次连续调平，目标 ≤ {TOLERANCE_DEG:g}°，超时 {TIMEOUT_S:g} 秒。'
                  '途中松开 RB 或 R3 会请求停止并退出。')
            print(f'以本次 RB+R3 生效时为起点，三维总漂移达到 {CONTINUOUS_DRIFT_MM:g} mm'
                  f' 或沿基座 −Y 下降达到 {CONTINUOUS_DOWN_MM:g} mm 将请求停止。')
            print(f'另检查快速下降，{DROP_WINDOW_S:g} 秒内下降达到 {RAPID_DROP_MM:g} mm 将请求停止。')
            if angle <= TOLERANCE_DEG:
                print('当前已在调平容差内，未发送指令。')
                return
        token = 'TRIAL' if trial else 'LEVEL'
        if input(f'确认无刀悬空、全程净空、无人进入工作区且独立急停可用，输入 {token} 继续：').strip() != token:
            raise SystemExit('已取消')
        wait_receiver_match(ros, node, pub, TOPIC)
        run(pad, sample, send, ros.ok, trial=trial)
    finally:
        try:
            if moving and ros.ok():
                send([0.] * 6)
        finally:
            pad.close()
            if node is not None:
                node.destroy_node()
            if ros.ok():
                ros.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError, RuntimeError, ValueError, KeyError) as exc:
        raise SystemExit(f'仅调平退出。请松开按键。{exc}') from None
