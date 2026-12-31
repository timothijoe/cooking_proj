"""Project-local B-arm horizontal jog, in 3 mm steps or continuous position mode."""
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
from .arm_tracking import LEAD_MM, PAUSE_MM, FOLLOW_LEAD_MM, FOLLOW_PAUSE_MM, FOLLOW_SPEED
from .gamepad_control import ABS_RY as RY, BTN_TR as RB, Mapping
from .linux_gamepad import LinuxGamepad
from .receiver_preflight import subscription_identity
from .wuji_mount import palm_rotation
from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_ENVELOPE
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import (
    rt_advanced, POSITION_LABEL, POSITION_FAST_LABEL, POSITION_FAST_SPEED, CM_LABEL, CM_TIMEOUT, CM_SPEED, CM_LEAD,
    LIVE_LABEL, LIVE_RADIUS, LIVE_GUARD, LIVE_ENVELOPE, ONCE_LABEL, REPEAT_LABEL)

STEP = 3.  # SDK base mm
TOL = .25
MAX_SPEED = 1.  # mm/s
PERIOD = .02  # refresh held velocity at 50 Hz, wire scale remains 10 Hz
MANUAL_HZ = 10.
LINE_NOTICE_MM = .60
HEIGHT_LIMIT_MM = .60
REFERENCE_CROSS_TRACK_MM = .60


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
    live = getattr(arm, 'position_live', False)
    repeat = getattr(arm, 'position_repeat', False)
    manual = getattr(arm, 'manual_height', False)
    radius = MANUAL_ENVELOPE if manual else LIVE_ENVELOPE if live or repeat else pair.RADIUS
    if manual:
        require(repeat and data.get('height70_v4') is True, '需要专用手动调高接收端')
    require(data.get('schema') == 'omi-sdk04-feedback-v1' and not data.get('walk_tag')
            and data.get('envelope_radius_mm') == radius, '反馈协议、包络或控制任务异常')
    require(np.linalg.norm(poses[1, :3, 3]-poses[0, :3, 3]) < 10., '右腕绝对偏差过大')
    if live or repeat:
        anchor = np.asarray(data.get('envelope_anchor_mm'), float)
        require(live != repeat and data.get('position_live',False) is live
                and data.get('position_repeat',False) is repeat and anchor.shape == (3,)
                and np.max(np.linalg.norm(poses[:, :3, 3]-anchor, axis=1)) < (MANUAL_ENVELOPE-1. if manual else LIVE_GUARD),
                '连续档或逐次联动锚点异常或超出接收端范围')
    else:
        bounds(arm, poses, np.zeros(3), 0.)


def describe(arm):
    poses = pair.pose(arm.data, position=arm.position_jog)
    validate(arm, poses)
    axis = forward(poses[0])
    print('右腕实测 XYZ', poses[0, :3, 3].round(3), 'mm')
    if getattr(arm, 'position_live', False):
        from .live_wrist import room
        anchor = np.array(arm.data['envelope_anchor_mm'])
        print('接收端启动中心 XYZ', anchor.round(3), 'mm')
        for sign, label in ((1, '前推'), (-1, '后拉')):
            left = room(poses[:,:3,3], anchor, sign*axis)
            print(f'{label}单位方向 {(sign*axis).round(3)}，至软件边界约 {max(0., left):.1f} mm')
        return poses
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


class ReferenceProgress:
    """Compare the receiver FK to the time integral of the published velocity."""
    def __init__(self, now):
        self.start = self.previous = now
        self.origin = self.requested = self.speed = 0.

    def check(self, now, reference):
        # The last published velocity is held until this tick. Never integrate
        # the proposed next command or assume a fixed control period.
        self.requested += self.speed * (now-self.previous)
        self.previous = now
        advance = reference-self.origin
        if advance >= .03:
            self.start, self.origin, self.requested = now, reference, 0.
        elif now-self.start >= 1. and self.requested >= .03 and advance < .5*self.requested:
            raise RuntimeError(f'接收端参考停滞，{now-self.start:.2f} 秒内请求约 '
                               f'{self.requested:.3f} mm，参考推进 {advance:.3f} mm')


class HorizontalFollow(pair.JogFollow):
    """Allow a slow extra band only after the wrist has measurably followed."""
    def __init__(self):
        super().__init__()
        self.mark = 0.
        self.last_motion = None
        self.limit = LEAD_MM

    def observe(self, now, actual, reference, added, echo_ok):
        if actual >= self.mark + .03:
            self.mark, self.last_motion = actual, now
        following = (echo_ok and reference >= actual >= .10 and self.last_motion is not None
                     and now-self.last_motion < 1.5 and actual >= self.mark-.03)
        self.limit = FOLLOW_LEAD_MM if following else LEAD_MM
        # If the wrist stops following with extra lead outstanding, command
        # zero instead of immediately tripping the old 0.65 mm threshold.
        if following or max(abs(reference-actual), added) <= LEAD_MM:
            self.pause_mm = FOLLOW_PAUSE_MM if following else PAUSE_MM

    def advance_cap(self, lag):
        normal = super().advance_cap(lag)
        if self.limit == LEAD_MM:
            return normal
        return min(super().advance_cap(lag, self.limit), max(normal, FOLLOW_SPEED))


class FastPositionFollow(HorizontalFollow):
    """Allow the faster ramp only for the dedicated position-mode sender."""
    acceleration = 3.  # mm/s², upward slew only
    speed_limit = MAX_SPEED

    def observe(self, now, actual, reference, added, echo_ok):
        super().observe(now, actual, reference, added, echo_ok)
        # Use the same fresh echo and measured progress gate as the lead budget.
        self.speed_limit = POSITION_FAST_SPEED if self.limit == FOLLOW_LEAD_MM else MAX_SPEED


class Position10Follow(HorizontalFollow):
    """The receiver independently checks each 5 ms FK target against the measured wrist."""
    def __init__(self):
        super().__init__()
        self.limit = CM_LEAD
        self.last_t = None
        self.last_v = .15

    def observe(self, now, actual, reference, added, echo_ok):
        self.following = echo_ok and .1 <= actual <= reference
        self.pause_mm = PAUSE_MM

    def command(self, t, goal, ref, actual, added, axial=None):
        lag = max(abs(ref-actual), added)
        require(lag < PAUSE_MM, f'位置跟踪偏差 {lag:.3f} mm，停止')
        left = max(0., goal-ref)
        dt = 0. if self.last_t is None else min(.025, max(0., t-self.last_t))
        self.last_t = t
        # Keep the first point small. Above 1 mm/s require both echo and measured progress.
        speed = min(CM_SPEED if self.following else MAX_SPEED,
                    self.last_v + 50.*dt,
                    np.sqrt(2.*50.*left), left/.08)
        self.last_v = speed
        return speed


class Step:
    def __init__(self, arm, poses, sign, now):
        self.sign = sign
        self.axis = sign*forward(poses[0])
        self.side = np.cross(self.axis, [0., 1., 0.])
        self.line_notice = False
        bounds(arm, poses, self.axis)
        self.origin = poses.copy()
        fast = getattr(arm, 'position_fast', False)
        self.max_speed = POSITION_FAST_SPEED if fast else MAX_SPEED
        self.follow = FastPositionFollow() if fast else HorizontalFollow()
        if getattr(arm, 'position_10', False):
            self.max_speed = CM_SPEED
            self.follow = Position10Follow()
            arm.trigger_ns = time.monotonic_ns()
        self.progress = pair.Progress(now, 0.)
        self.started = now
        self.receiver = ReferenceProgress(now)
        self.stopped = self.stable = None
        self.done = False
        arm.jog_vector = self.axis.copy()
        print('锁定本步 ΔXYZ', (STEP*self.axis).round(3), 'mm，保持 RB', flush=True)

    def tick(self, poses, offset, added, now, *, echo_ok):
        d = poses[:, :3, 3]-self.origin[:, :3, 3]
        a, b = d @ self.axis
        self.actual, self.reference = float(a), float(b)
        require(now-self.started < 15., '单步超时')
        require(-.2 <= a <= STEP+.25 and -.1 <= b <= STEP+.12, '手腕反向或超程')
        # The measured wrist can give under impedance. Its lateral error is
        # diagnostic. Keep vertical clearance and check the commanded path.
        require(np.max(np.abs(d[:, 1])) < HEIGHT_LIMIT_MM,
                f'高度变化达到 {HEIGHT_LIMIT_MM:g} mm，实测 ΔY {d[0,1]:+.3f} mm，参考 ΔY {d[1,1]:+.3f} mm')
        ref_deviation = np.linalg.norm(d[1]-b*self.axis)
        require(ref_deviation < REFERENCE_CROSS_TRACK_MM,
                f'接收端参考轨迹异常，参考偏移 {ref_deviation:.3f} mm')
        angle = np.linalg.norm(poses[:, :3, :3]-self.origin[:, :3, :3], axis=(1, 2))
        require(angle.max() < .012, '腕部朝向变化过大')
        self.progress.check(now, a, b, STEP)
        side = float(d[0] @ self.side)
        deviation = np.hypot(side, d[0,1])
        if not self.line_notice and deviation >= LINE_NOTICE_MM:
            self.line_notice = True
            print(f'实测直线偏移 {deviation:.3f} mm，水平侧移 {side:+.3f} mm，'
                  f'ΔY {d[0,1]:+.3f} mm，仅提示。', flush=True)
        if self.stopped is None and (STEP-b <= .025 or a >= STEP):
            self.stopped = now
        if self.stopped is not None:
            remaining = np.linalg.norm(d[0]-STEP*self.axis)
            require(now-self.stopped < 2., f'到位未通过复核，实测 {a:.3f} mm，参考 {b:.3f} mm，'
                    f'三维位置差 {remaining:.3f} mm，容差 {TOL:g} mm')
            if (remaining > TOL or abs(b-STEP) > .12
                    or angle.max() > .0037 or added > TOL):
                self.stable = None
            elif self.stable is None or np.linalg.norm(d[0]-self.rest) > .05:
                self.stable, self.rest = now, d[0].copy()
            elif now-self.stable >= .5:
                self.done = True
            return 0.
        self.receiver.check(now, b)
        self.follow.observe(now, a, b, added, echo_ok)
        v = self.follow.command(now, STEP, b, a, added, float(offset @ self.axis))
        require(self.follow.paused is None, f'跟踪偏差达到 {self.follow.pause_mm:g} mm，取消本步')
        return min(self.max_speed, v)


def capture(task, arm, poses, added, stage, speed=0., reason=None):
    row = feedback_snapshot(arm.data)
    row['position_bootstrap'] = arm.data.get('position_bootstrap', False)
    row['speed_limit_mm_s'] = task.max_speed
    delta = poses[:, :3, 3]-task.origin[:, :3, 3]
    distance = delta @ task.axis
    side = delta @ task.side
    deviation = np.hypot(side, delta[:,1])
    row.update(stage=stage, axis=task.axis.tolist(),
               actual_mm=float(distance[0]), reference_mm=float(distance[1]),
               lateral_mm=float(side[0]), height_delta_mm=float(delta[0,1]),
               line_deviation_mm=float(deviation[0]), reference_line_deviation_mm=float(deviation[1]),
               speed_mm_s=float(speed), added_mm=float(added), done=task.done,
               lead_limit_mm=task.follow.limit, requested_since_mark_mm=task.receiver.requested,
               reference_since_mark_mm=float(distance[1]-task.receiver.origin))
    if reason:
        row['reason'] = reason
    return row


def last_step_report(trace):
    start = max(i for i, row in enumerate(trace) if row['stage'] == 'trigger')
    rows = [r for r in trace[start:] if not r.get('position_bootstrap')]
    if len(rows) < 2:
        return
    try:
        label = '首点回读后，' if trace[start].get('position_bootstrap') else '最后一步，'
        print(label+summary(response(rows)), flush=True)
    except (ValueError, KeyError, TypeError) as exc:
        print(f'最后一步诊断数据不足，{exc}', flush=True)


def run(arm, pad, stick, ok, trace, *, clock=time.monotonic, sleep=time.sleep):
    # Never carry an old trigger across the prompt, discovery or preflight.
    base = describe(arm)
    baseline = pair.start_sample(base, arm.data, wrist_jog=True)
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
                    pair.start_sample(poses, arm.data, wrist_jog=True)
                    task = Step(arm, poses, sign, now)
                    arm.publish(0.)
                    trace.append(capture(task, arm, poses, added, 'trigger'))
            else:
                try:
                    echo = np.asarray(arm.data['controller_cmd_deg'])-arm.data['reference_joint_deg']
                    v = task.tick(poses, offset-baseline, added, now,
                                  echo_ok=echo.shape == (7,) and np.max(abs(echo)) < .005)
                except RuntimeError as exc:
                    # Preserve the frame that tripped the watchdog. Only the
                    # finally block sends the stop; no retry or file I/O here.
                    trace.append(capture(task, arm, poses, added, 'aborted', reason=str(exc)))
                    raise
                require(0 <= v <= task.max_speed and clock()-begin < .1, '速度或计算时间异常')
                arm.publish(v)
                task.receiver.speed = v
                trace.append(capture(task, arm, poses, added, 'done' if task.done else 'tracking', v))
                if task.done:
                    if arm.position_jog:
                        print(f'位置模式单步完成，实测 {task.actual:.3f} mm。请松开 RB，观察停稳。', flush=True)
                        return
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
        pair.preflight(arm, wrist_jog=True)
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
    pair.start_sample(poses, arm.data, wrist_jog=True)
    print(f'{stage}，右臂状态、指令连续性和关节偏差已核对。', flush=True)


def check_receiver(node, topic, *, position=False, fast=False, cm=False, live=False):
    from .receiver_preflight import ReceiverUnavailable, discovery_environment, inspect_receiver
    try:
        inspect_receiver(topic, timeout=8., require_connected=True,
                         expected_manual_rate=MANUAL_HZ, existing_node=node,
                         expected_limits=(LIVE_ENVELOPE if live else pair.RADIUS, CM_TIMEOUT if cm else .12))
    except ReceiverUnavailable:
        profile = 'position-live ' if live else 'position-10 ' if cm else 'position-fast ' if fast else 'position ' if position else ''
        raise RuntimeError(
            '8 秒内未发现 /delta_ctrl_node/get_parameters，未发送运动指令。\n'
            '请检查终端 1 的右臂接收端。若已退出且没有其他接收端，请在确认现场条件后启动\n'
            f'  COOKING_OMI_HARDWARE=1 bash tools/real/wrist_jog.sh {profile}receiver\n'
            '等到显示“delta_ctrl_node 启动”并保持终端 1 运行，再在终端 2 重试。\n'
            '若接收端仍在运行，请勿重复启动，核对两个终端的 ROS 环境。\n'
            + discovery_environment()) from None


class RightArm(pair.Arm):
    """Use the local feedback reader. Only emit base-frame horizontal translations."""
    start_samples = None
    position_fast = False
    position_10 = False
    position_live = False
    position_once = False
    position_repeat = False
    position_home = False
    position_combo = False

    def update(self, msg):
        super().update(msg)
        require(self.data.get('arm') == 'B', '收到非右臂 B 的反馈，请检查接收端')
        require(self.data.get('position_fast', False) is self.position_fast
                and self.data.get('position_home', False) is self.position_home
                and self.data.get('position_combo', False) is self.position_combo
                and self.data.get('position_10', False) is self.position_10
                and self.data.get('position_repeat', False) is self.position_repeat
                and self.data.get('position_once', False) is self.position_once
                and self.data.get('position_live', False) is self.position_live,
                '快慢档不匹配，请让 receiver 和手柄使用同一个档位')

    def sample(self, timeout=.08):
        previous = self.seq
        poses = super().sample(timeout)
        # Use stamps of accepted samples, not callbacks during ROS discovery.
        stamp = self.data['host_ns']
        prior_stamp = getattr(self, '_sample_stamp', None)
        elapsed_ms = None if prior_stamp is None else (stamp-prior_stamp)/1e6
        # Planning a preset can pause this reader. Feedback age and control
        # deadlines are checked independently and are never extended here.
        if not rt_advanced(previous, self.seq, elapsed_ms, max_gap_ms=1000.):
            raise RuntimeError(f'反馈帧号回退或异常，帧 {previous} → {self.seq}，间隔 {elapsed_ms} ms')
        self._sample_stamp = stamp
        if previous is not None and self.seq < previous:
            print(f'右臂反馈计数回绕，帧 {previous} → {self.seq}，间隔 {elapsed_ms:.2f} ms。',flush=True)
        if self.pub is not None:
            endpoints = self.node.get_subscriptions_info_by_topic(pair.TOPIC)
            require(self.pub.get_subscription_count() == len(endpoints) == 1
                    and subscription_identity(endpoints), '接收端丢失或冲突')
        if self.start_samples is not None:
            self.start_samples.append((poses, self.data))
        return poses

    def publish(self, speed):
        limit = CM_SPEED if self.position_10 or self.position_live else POSITION_FAST_SPEED if self.position_fast else MAX_SPEED
        require(0. <= speed <= limit, '腕部速度超限')
        data = [0.]*6
        if speed:
            if self.position_10 or self.position_live:
                key = 'position_live' if self.position_live else 'position_10'
                require(self.position_jog and self.data.get(key) is True
                        and self.data.get('position_jog') is True
                        and 0 <= time.time_ns()-self.data['host_ns'] < 30_000_000,
                        '缺少新鲜的位置 10 mm/s 档反馈')
            if self.position_fast:
                require(self.position_jog and self.data.get('position_fast') is True
                        and self.data.get('position_jog') is True, '缺少位置快档反馈')
            require(self.data.get('arm') == 'B' and 0 <= time.time_ns()-self.data['host_ns'] < 80_000_000,
                    '缺少新鲜的右臂 B 反馈')
            axis = self.jog_vector
            require(axis.shape == (3,) and axis[1] == 0. and abs(np.linalg.norm(axis)-1.) < 1e-8,
                    '水平移动方向无效')
            data[:3] = (axis*(speed/MANUAL_HZ)).tolist()
        self.msg.layout.dim[0].label = POSITION_LABEL if self.position_jog else 'xbox:base'
        if self.position_fast:
            self.msg.layout.dim[0].label = POSITION_FAST_LABEL
        if self.position_10 or self.position_live:
            prefix = LIVE_LABEL if self.position_live else CM_LABEL
            if self.position_once:
                prefix = REPEAT_LABEL if self.position_repeat else ONCE_LABEL
            if self.position_combo:
                from ros2.arm_delta_cmd.arm_delta_cmd.cplus_control import WALK, SURFACE_X
                prefix = SURFACE_X if getattr(self,"manual_height",False) else WALK
            self.msg.layout.dim[0].label = f'{prefix}{self.trigger_ns}:{time.monotonic_ns()}'
        self.msg.data = data
        self.pub.publish(self.msg)


def session(stack, mode, device, stick, *, zt, position=False, fast=False, cm=False, live=False):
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
    check_receiver(node, pair.TOPIC, position=position, fast=fast, cm=cm, live=live)

    arm = RightArm(node, ros)
    arm.position_jog = position
    arm.position_fast = fast
    arm.position_10 = cm and not live
    arm.position_live = live
    start_feedback(arm, '只读预检' if mode == 'check' else '运行前预检', zt=zt, save=recording)
    original = describe(arm)
    if position:
        tool = arm.data['controller_tool']
        gap = np.linalg.norm(original[1,:3,3]-original[0,:3,3])
        print(f"已确认 B 臂位置跟随，速度 {tool['vel_ratio']:g}%，加速度 {tool['acc_ratio']:g}%，"
              f"当前目标与实测差 {gap:.3f} mm。")
    if mode == 'check':
        print('只读预检结束，未创建运动发布端。')
        return
    pad = open_pad(stack, device)
    code = 'LIVE' if live else 'JOG3'
    if live:
        print(f'请核对启动中心前后各 {LIVE_RADIUS:g} mm 的整段空间，包括指尖和左手道具。')
    require(input('仅 B 臂，确认空手悬空、手指失能、工具参数和方向正确、全程净空、人员已离开、'
                  f'急停可用且控制独占。输入 {code} 继续：').strip() == code, '取消')
    arm.pub = node.create_publisher(Float64MultiArray, pair.TOPIC, 1)
    deadline = time.monotonic()+4.
    while arm.pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        ros.spin_once(node, timeout_sec=.02)
    require(arm.pub.get_subscription_count() == 1, '需要唯一接收端')
    # Discard any feedback previously read during publisher discovery.
    arm.seq = arm.data['rt_frame']
    arm._sample_stamp = arm.data['host_ns']
    start_feedback(arm, '确认后复核', zt=zt)
    current = pair.pose(arm.data, position=position)
    require(np.max(np.linalg.norm(current[:, :3, 3]-original[:, :3, 3], axis=1)) < .35
            and np.max(abs(current[:, :3, :3]-original[:, :3, :3])) < .003,
            '确认期间姿态变化，请重新预检')
    if live:
        from .live_wrist import run_live
        def save(rows):
            path = recording(f"position_live_wrist_{rows[0]['host_ns']}.json")
            with path.open('x') as out:
                json.dump(rows, out, allow_nan=False)
            print('连续移动记录', path, flush=True)
        return run_live(arm, pad, stick, ros.ok, current, forward(current[0]), validate, save)
    trace = []
    try:
        run(arm, pad, stick, ros.ok, trace)
    finally:
        if trace:
            prefix = ('position_fast' if fast else 'position') if position else ('zt_omi' if zt else 'omi')
            if cm:
                prefix = 'position_10'
            path = recording(f"{prefix}_wrist_jog_{trace[0]['host_ns']}.json")
            path.write_text(json.dumps(trace))
            print('单步记录', path)
            last_step_report(trace)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('offline', 'pad', 'check', 'run'), nargs='?', default='offline')
    parser.add_argument('--device', default='/dev/input/js0')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--zt-omi', action='store_true')
    group.add_argument('--position', action='store_true')
    speeds = parser.add_mutually_exclusive_group()
    speeds.add_argument('--fast', action='store_true')
    speeds.add_argument('--cm', action='store_true')
    parser.add_argument('--live', action='store_true')
    args = parser.parse_args()
    if args.live and not args.cm:
        parser.error('连续移动请使用 position-live 入口')
    if (args.fast or args.cm) and not args.position:
        parser.error('快档仅用于右臂位置跟随')
    if args.live:
        from .live_wrist import LiveStick
        stick = LiveStick(Mapping())
        print(f'仅右臂 B 位置跟随，水平连续前后，上限 {CM_SPEED:g} mm/s。'
              f'从接收端启动点前后各 {LIVE_RADIUS:g} mm，回中或松开 RB 停发，不连接灵巧手。', flush=True)
    else:
        stick = Stick(Mapping())
        print('本项目右臂 B · 水平前后 3 mm · RB + 右摇杆', flush=True)
    if args.position and not args.live:
        print('仅沿用右臂位置跟随，每次运行最多一步。程序不切换模式，不连接灵巧手。', flush=True)
        print(f'水平速度上限 {CM_SPEED if args.cm else POSITION_FAST_SPEED if args.fast else MAX_SPEED:g} mm/s。', flush=True)
    if args.mode == 'run':
        print(f'实测直线偏移仅提示。高度变化达到 {HEIGHT_LIMIT_MM:g} mm 或接收端参考偏移'
              f'达到 {REFERENCE_CROSS_TRACK_MM:g} mm 请求停止。', flush=True)
        if args.cm:
            print(f'接收端限制参考与实测差 {CM_LEAD:g} mm，输入超时 {CM_TIMEOUT:g} 秒。', flush=True)
        else:
            print(f'新增跟踪偏差预算 {LEAD_MM:g} mm，确认实动后最高 {FOLLOW_LEAD_MM:g} mm，'
                  f'额外区间限速 {FOLLOW_SPEED:g} mm/s。', flush=True)
    with ExitStack() as stack:
        if args.mode == 'offline':
            from .poses import right_standard
            axis = forward(np.array(right_standard()['tcp_pose']))
            if args.live:
                print('离线示例，平掌悬停 01。前推单位方向', axis.round(3), '后拉取反。')
                print('pad 仅预览摇杆速度，receiver 接收，check 只读预检，run 连续操作。')
                return
            print('离线示例，平掌悬停 01。前推 ΔXYZ', (STEP*axis).round(3), 'mm，后拉取反。')
            print('pad 只读手柄，receiver 启动本项目右臂接收端，check 预检，run 单步。')
        elif args.mode == 'pad':
            pad = open_pad(stack, args.device)
            print('仅预览手柄。全部松开回中，再按住 RB 后前推或后拉，Ctrl+C 退出。', flush=True)
            previous = None
            while True:
                sign = stick.poll(pad)
                if args.live:
                    if round(sign,1) != previous:
                        print(f'请求前向速度 {sign:+.1f} mm/s（预览）', flush=True)
                        previous = round(sign,1)
                elif sign:
                    print('前进 3 mm' if sign > 0 else '后退 3 mm', '（预览）', flush=True)
                time.sleep(PERIOD)
        else:
            session(stack, args.mode, args.device, stick, zt=args.zt_omi, position=args.position, fast=args.fast, cm=args.cm, live=args.live)


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, RuntimeError, ValueError, KeyError, OSError, EOFError) as exc:
        raise SystemExit(f'已退出，请松开 RB。{exc}') from None
