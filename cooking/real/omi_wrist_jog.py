"""Project-local B-arm jog. One RB + stick deflection per horizontal 3 mm step."""
import argparse
from contextlib import ExitStack
import json
import os
import signal
import subprocess
import time

import numpy as np

from . import wuji_pair as pair
from .arm_response import feedback_snapshot, response, summary
from .gamepad_control import ABS_RY as RY, BTN_TR as RB, Mapping
from .linux_gamepad import LinuxGamepad
from .receiver_preflight import subscription_identity
from .wuji_mount import palm_rotation

STEP = 3.  # SDK base mm
TOL = .25
MAX_SPEED = 1.  # mm/s
PERIOD = .02  # refresh held velocity at 50 Hz, wire scale remains 10 Hz
MANUAL_HZ = 10.


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def forward(pose):
    axis = -palm_rotation(pose[:3, :3])[:, 2]
    axis[1] = 0.  # +Y is vertical in B's SDK base
    length = np.linalg.norm(axis)
    require(np.isfinite(length) and length >= .10, '手腕前向接近竖直，不能确定水平前向')
    return axis / length


class Stick:
    """OMI RB deadman. Only a fresh RY deflection can start a step."""
    def __init__(self, mapping):
        self.mapping = mapping
        self.released = self.centered = False

    def poll(self, pad, busy=0):
        # One read per tick, including idle. Guard against a held stick on RB press.
        require(pad.poll(), '手柄断开或读取失败 '+pad.error)
        action = self.mapping.action(pad.axes)
        keys = {k for k, down in pad.buttons.items() if down}
        events = [(k, v) for k, v, init in pad.button_events if not init]
        require(keys <= {RB} and all(k == RB for k, _ in events), '收到其他按键')
        require(RY in pad.axes and all(pad.axes.get(i, -1.) < -.8 for i in (2, 5)), '检查扳机与右摇杆')
        require(not action[1:].any(), '仅允许右摇杆前后输入')
        neutral = not action[0]
        if RB not in keys or (RB, False) in events:
            self.released = not keys and neutral
            self.centered = False
            require(not busy, 'RB 已松开，取消剩余行程')
        elif busy:
            self.centered = False
            require(action[0]*busy >= 0, '运动中反向输入，取消剩余行程')
        elif self.released:
            if neutral:
                self.centered = True
            elif self.centered and abs(pad.axes[RY]) >= .65:
                self.centered = False
                return 1 if action[0] > 0 else -1
        return 0


def bounds(arm, poses, vector, step=STEP):
    peak = pair.travel(poses, arm.data, 1, step, 1, vector)
    require(peak < pair.RADIUS - 1., '靠近接收端包络边界，取消本步')


def validate(arm, poses):
    data = arm.data
    require(data.get('schema') == 'omi-sdk04-feedback-v1' and not data.get('walk_tag')
            and data.get('envelope_radius_mm') == pair.RADIUS == 21., '反馈协议、包络或控制任务异常')
    require(np.linalg.norm(poses[1, :3, 3]-poses[0, :3, 3]) < 10., '右腕绝对偏差过大')
    bounds(arm, poses, np.zeros(3), 0.)


def describe(arm):
    poses = pair.pose(arm.data)
    validate(arm, poses)
    axis = forward(poses[0])
    print('右腕实测 XYZ', poses[0, :3, 3].round(3), 'mm')
    allowed = set()
    for sign, label in ((1, '前推'), (-1, '后拉')):
        try:
            bounds(arm, poses, sign*axis)
        except RuntimeError as exc:
            print(label, '不可用', exc)
        else:
            print(label, '基座 ΔXYZ', (sign*STEP*axis).round(3), 'mm')
            allowed.add(sign)
    require(allowed, '两个方向均无足够行程')
    return poses


class Step:
    def __init__(self, arm, poses, sign, now):
        self.sign = sign
        self.axis = sign*forward(poses[0])
        bounds(arm, poses, self.axis)
        self.origin = poses.copy()
        self.follow = pair.JogFollow()
        self.progress = pair.Progress(now, 0.)
        self.started = now
        self.last_advance, self.last_reference = now, 0.
        self.stopped = self.stable = None
        self.done = False
        arm.jog_vector = self.axis.copy()
        print('锁定本步 ΔXYZ', (STEP*self.axis).round(3), 'mm，保持 RB', flush=True)

    def tick(self, poses, offset, added, now):
        d = poses[:, :3, 3]-self.origin[:, :3, 3]
        a, b = d @ self.axis
        self.actual, self.reference = float(a), float(b)
        require(now-self.started < 15., '单步超时')
        require(-.2 <= a <= STEP+.25 and -.1 <= b <= STEP+.12, '手腕反向或超程')
        require(np.max(np.linalg.norm(d-np.outer([a, b], self.axis), axis=1)) < .6,
                '偏离水平直线')
        angle = np.linalg.norm(poses[:, :3, :3]-self.origin[:, :3, :3], axis=(1, 2))
        require(angle.max() < .012, '腕部朝向变化过大')
        self.progress.check(now, a, b, STEP)
        if self.stopped is None and (STEP-b <= .025 or a >= STEP):
            self.stopped = now
        if self.stopped is not None:
            require(now-self.stopped < 2., f'到位未通过复核，实测 {a:.3f} mm，参考 {b:.3f} mm')
            if (np.linalg.norm(d[0]-STEP*self.axis) > TOL or abs(b-STEP) > .12
                    or angle.max() > .0037 or added > TOL):
                self.stable = None
            elif self.stable is None or np.linalg.norm(d[0]-self.rest) > .05:
                self.stable, self.rest = now, d[0].copy()
            elif now-self.stable >= .5:
                self.done = True
            return 0.
        if b >= self.last_reference + .03:
            self.last_advance, self.last_reference = now, b
        require(now-self.last_advance < 1., '接收端参考停滞，不继续发送')
        v = self.follow.command(now, STEP, b, a, added, float(offset @ self.axis))
        require(self.follow.paused is None, '跟踪滞后，取消本步，不自动重试')
        return min(MAX_SPEED, v)


def capture(task, arm, poses, added, stage, speed=0., reason=None):
    row = feedback_snapshot(arm.data)
    distance = (poses[:, :3, 3]-task.origin[:, :3, 3]) @ task.axis
    row.update(stage=stage, axis=task.axis.tolist(),
               actual_mm=float(distance[0]), reference_mm=float(distance[1]),
               speed_mm_s=float(speed), added_mm=float(added), done=task.done)
    if reason:
        row['reason'] = reason
    return row


def last_step_report(trace):
    start = max(i for i, row in enumerate(trace) if row['stage'] == 'trigger')
    rows = trace[start:]
    if len(rows) < 2:
        return
    try:
        print('最后一步，'+summary(response(rows)), flush=True)
    except (ValueError, KeyError, TypeError) as exc:
        print(f'最后一步诊断数据不足，{exc}', flush=True)


def run(arm, pad, stick, ok, trace, *, clock=time.monotonic, sleep=time.sleep):
    # Never carry an old trigger across the prompt, discovery or preflight.
    base = describe(arm)
    baseline = pair.start_sample(base, arm.data)
    hold = base.copy()
    task = None
    last = clock()
    deadline = last + 60.
    print('就绪。全部松开回中，再按住 RB，右摇杆前推或后拉。', flush=True)
    try:
        while ok():
            begin = clock()
            poses = arm.sample()
            now = clock()
            require(0 <= now-last < .1, '控制周期超时')
            last = now
            validate(arm, poses)
            sign = stick.poll(pad, task.sign if task else 0)
            offset = pair.controller_offset(arm.data)
            added = pair.tracking(offset, baseline)
            delta = poses[:, :3, 3]-base[:, :3, 3]
            require(np.linalg.norm(delta[1]-delta[0]) < .85, '参考和实测累计位移偏差过大')
            if task is None:
                require(now < deadline, '等待输入超时')
                require(np.all(np.linalg.norm(poses[:, :3, 3]-hold[:, :3, 3], axis=1) < [.35, .1]),
                        '静止期间手腕发生位移')
                if sign:
                    pair.start_sample(poses, arm.data)
                    task = Step(arm, poses, sign, now)
                    arm.publish(0.)
                    trace.append(capture(task, arm, poses, added, 'trigger'))
            else:
                try:
                    v = task.tick(poses, offset-baseline, added, now)
                except RuntimeError as exc:
                    # Preserve the frame that tripped the watchdog. Only the
                    # finally block sends the stop; no retry or file I/O here.
                    trace.append(capture(task, arm, poses, added, 'aborted', reason=str(exc)))
                    raise
                require(0 <= v <= MAX_SPEED and clock()-begin < .1, '速度或计算时间异常')
                arm.publish(v)
                trace.append(capture(task, arm, poses, added, 'done' if task.done else 'tracking', v))
                if task.done:
                    print(f'本步完成，沿选定方向实测 {task.actual:.3f} mm。回中后可再推，或松开 RB。', flush=True)
                    task = None
                    hold = poses.copy()
                    deadline = now + 60.
            sleep(max(0., PERIOD-(clock()-begin)))
        raise RuntimeError('ROS 已关闭')
    finally:
        if task is not None and ok():
            arm.publish(0.)


def open_pad(stack, device):
    require(subprocess.run(['fuser', '-s', device]).returncode == 1, '手柄已被占用')
    pad = LinuxGamepad(device)
    stack.callback(pad.close)
    require(pad.poll(), '手柄不可用 '+pad.error)
    return pad


def start_report(samples, stage, save=None):
    """Explain OMI's decision from the exact samples it used, without resampling."""
    xyz = np.array([[poses[0, :3, 3], poses[1, :3, 3], pair.controller_offset(data)]
                    for poses, data in samples])
    lengths = np.linalg.norm(xyz-xyz[0], axis=2)
    names = ('腕部实测', '接收端参考', '关节折算偏差')
    j2 = np.ptp([pair.j2_sample(data) for _, data in samples], axis=0)
    print(f'{stage}，{len(samples)} 帧相对首帧的最大变化，要求每项 < 0.100 mm')
    for i, name in enumerate(names):
        peak = int(lengths[:, i].argmax())
        print(f'  {name} {lengths[peak,i]:.5f} mm（第 {peak+1} 帧），'
              f'末帧变化 {lengths[-1,i]:.5f} mm')
    print('  J2 目标、实测、偏差的峰峰值（°）', j2.round(6).tolist(), flush=True)
    if save is not None:
        path = save(f"omi_jog_start_{samples[0][1]['host_ns']}.json")
        rows = [dict(host_ns=data['host_ns'], rt_frame=data['rt_frame'],
                     actual_mm=row[0].tolist(), reference_mm=row[1].tolist(),
                     joint_bias_mm=row[2].tolist(), j2_deg=pair.j2_sample(data).tolist())
                for row, (_, data) in zip(xyz, samples)]
        path.write_text(json.dumps(dict(stage=stage, samples=rows), ensure_ascii=False))
        print('起步诊断记录', path, flush=True)


def preflight(arm, stage, save=None):
    # The local arm/hand preflight raises SystemExit on failed stability.
    arm.start_samples = []
    try:
        pair.preflight(arm)
    finally:
        samples, arm.start_samples = arm.start_samples, None
        if len(samples) == 100:
            try:
                start_report(samples, stage, save)
            except (OSError, ValueError, RuntimeError, KeyError, TypeError) as exc:
                print(f'起步诊断输出失败，保留 OMI 原判定。{exc}', flush=True)


def start_feedback(arm, stage, *, zt, save=None):
    if not zt:
        preflight(arm, stage, save)
        return
    poses = arm.sample(3.)
    validate(arm, poses)
    pair.start_sample(poses, arm.data)
    print(f'{stage}，右臂状态、指令连续性和关节偏差已核对。', flush=True)


def check_receiver(node, topic):
    from .receiver_preflight import ReceiverUnavailable, discovery_environment, inspect_receiver
    try:
        inspect_receiver(topic, timeout=8., require_connected=True,
                         expected_manual_rate=MANUAL_HZ, expected_limits=(21., .12), existing_node=node)
    except ReceiverUnavailable:
        raise RuntimeError(
            '8 秒内未发现 /delta_ctrl_node/get_parameters，未发送运动指令。\n'
            '请检查终端 1 的右臂接收端。若已退出且没有其他接收端，请在确认现场条件后启动\n'
            '  COOKING_OMI_HARDWARE=1 bash tools/real/wrist_jog.sh receiver\n'
            '等到显示“delta_ctrl_node 启动”并保持终端 1 运行，再在终端 2 重试。\n'
            '若接收端仍在运行，请勿重复启动，核对两个终端的 ROS 环境。\n'
            + discovery_environment()) from None


class RightArm(pair.Arm):
    """Use the local feedback reader. Only emit base-frame horizontal translations."""
    start_samples = None

    def update(self, msg):
        super().update(msg)
        require(self.data.get('arm') == 'B', '收到非右臂 B 的反馈，请检查接收端')

    def sample(self, timeout=.08):
        previous = self.seq
        poses = super().sample(timeout)
        require(previous is None or self.seq > previous, '反馈帧号回退')
        if self.pub is not None:
            endpoints = self.node.get_subscriptions_info_by_topic(pair.TOPIC)
            require(self.pub.get_subscription_count() == len(endpoints) == 1
                    and subscription_identity(endpoints), '接收端丢失或冲突')
        if self.start_samples is not None:
            self.start_samples.append((poses, self.data))
        return poses

    def publish(self, speed):
        require(0. <= speed <= MAX_SPEED, '腕部单步速度超限')
        data = [0.]*6
        if speed:
            require(self.data.get('arm') == 'B' and 0 <= time.time_ns()-self.data['host_ns'] < 80_000_000,
                    '缺少新鲜的右臂 B 反馈')
            axis = self.jog_vector
            require(axis.shape == (3,) and axis[1] == 0. and abs(np.linalg.norm(axis)-1.) < 1e-8,
                    '水平移动方向无效')
            data[:3] = (axis*(speed/MANUAL_HZ)).tolist()
        self.msg.layout.dim[0].label = 'xbox:base'
        self.msg.data = data
        self.pub.publish(self.msg)


def session(stack, mode, device, stick, *, zt):
    from .resources import recording, require_hardware
    require_hardware()
    require(os.environ.get('ROS_DOMAIN_ID') == '117' and
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST', '请使用 wrist_jog.sh')
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(ros.shutdown)
    node = ros.create_node('omi_horizontal_jog', enable_rosout=False, start_parameter_services=False)
    stack.callback(node.destroy_node)
    check_receiver(node, pair.TOPIC)

    arm = RightArm(node, ros)
    start_feedback(arm, '只读预检' if mode == 'check' else '运行前预检', zt=zt, save=recording)
    original = describe(arm)
    if mode == 'check':
        print('只读预检结束，未创建运动发布端。')
        return
    pad = open_pad(stack, device)
    require(input('仅 B 臂，确认空手悬空、手指失能、工具参数和方向正确、全程净空、人员已离开、'
                  '急停可用且控制独占。输入 JOG3 继续：').strip() == 'JOG3', '取消')
    arm.pub = node.create_publisher(Float64MultiArray, pair.TOPIC, 1)
    deadline = time.monotonic()+4.
    while arm.pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        ros.spin_once(node, timeout_sec=.02)
    require(arm.pub.get_subscription_count() == 1, '需要唯一接收端')
    # Discard any feedback previously read during publisher discovery.
    arm.seq = arm.data['rt_frame']
    start_feedback(arm, '确认后复核', zt=zt)
    current = pair.pose(arm.data)
    require(np.max(np.linalg.norm(current[:, :3, 3]-original[:, :3, 3], axis=1)) < .35
            and np.max(abs(current[:, :3, :3]-original[:, :3, :3])) < .003,
            '确认期间姿态变化，请重新预检')
    trace = []
    try:
        run(arm, pad, stick, ros.ok, trace)
    finally:
        if trace:
            prefix = 'zt_omi' if zt else 'omi'
            path = recording(f"{prefix}_wrist_jog_{trace[0]['host_ns']}.json")
            path.write_text(json.dumps(trace))
            print('单步记录', path)
            last_step_report(trace)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('offline', 'pad', 'check', 'run'), nargs='?', default='offline')
    parser.add_argument('--device', default='/dev/input/js0')
    parser.add_argument('--zt-omi', action='store_true')
    args = parser.parse_args()
    stick = Stick(Mapping())
    print('本项目右臂 B · 水平前后 3 mm · RB + 右摇杆', flush=True)
    with ExitStack() as stack:
        if args.mode == 'offline':
            from .poses import right_standard
            axis = forward(np.array(right_standard()['tcp_pose']))
            print('离线示例，平掌悬停 01。前推 ΔXYZ', (STEP*axis).round(3), 'mm，后拉取反。')
            print('pad 只读手柄，receiver 启动本项目右臂接收端，check 预检，run 单步。')
        elif args.mode == 'pad':
            pad = open_pad(stack, args.device)
            print('仅预览手柄。全部松开回中，再按住 RB 后前推或后拉，Ctrl+C 退出。', flush=True)
            while True:
                sign = stick.poll(pad)
                if sign:
                    print('前进 3 mm' if sign > 0 else '后退 3 mm', '（预览）', flush=True)
                time.sleep(PERIOD)
        else:
            session(stack, args.mode, args.device, stick, zt=args.zt_omi)


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, RuntimeError, ValueError, KeyError, OSError, EOFError) as exc:
        raise SystemExit(f'已退出，请松开 RB。{exc}') from None
