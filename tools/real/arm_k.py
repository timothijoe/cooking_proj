"""B arm only. Passive ROS check, or exclusive SDK04 ramp with onsite authorization."""
import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

from cooking.real import wuji_air as hand, wuji_pair as pair
from cooking.real.arm_k_ramp import Monitor, PROFILES, FIRM_PROFILES, FULL, ramp, stable, summary
from cooking.real.arm_stiffness import FIRM_K, FIRM_D, check_firm_range
from cooking.real.arm_tracking import PAUSE_MM, StartWindow
from cooking.real.flat_home import validate
from cooking.real.distance_jog import array
from cooking.real.gamepad_control import Mapping
from cooking.real.linux_gamepad import LinuxGamepad
from cooking.real.resources import PROJECT, recording, require_hardware
from cooking.real.wuji_air import RB, require
from .backup_arm_kd import collect
from ros2.arm_delta_cmd.arm_delta_cmd.joint_impedance import matches_project


def describe(frames):
    """Report endpoint geometry separately from the first-order controller echo estimate."""
    fb = frames[-1]
    print(summary(fb['controller_tool']))
    gap = array(fb['reference_tcp_pose'], (4,4))[:3,3]-array(fb['tcp_pose'], (4,4))[:3,3]
    q = array(fb['q_deg'], (7,))
    dq = array(fb['controller_cmd_deg'], (7,))-q
    contributions = 1000*array(fb['jacobian'], (6,7))[:3]*np.deg2rad(dq)
    estimate = contributions.sum(axis=1)
    print(f'末帧参考减实测 XYZ {gap.round(3).tolist()} mm，三维距离 {np.linalg.norm(gap):.3f} mm，'
          f'控制器目标差线性估计 {np.linalg.norm(estimate):.3f} mm。')
    if np.linalg.norm(estimate) > 1.e-6:
        projection = contributions.T @ (estimate/np.linalg.norm(estimate))
        j = int(np.argmax(projection))
        print(f'沿估计偏差方向贡献最大的是 J{j+1}，约 {projection[j]:.3f} mm，'
              f'该轴目标减实测 {dq[j]:+.5f}°。')
    if fb.get('servo_cmd_deg') is not None:
        servo_gap = np.max(abs(array(fb['servo_cmd_deg'], (7,))-q))
        print(f'七轴伺服指令反馈与实测最大差 {servo_gap:.5f}°。')


def firm_report(fb):
    tool = fb['controller_tool']
    delta = np.subtract(fb['controller_cmd_deg'], fb['q_deg'])
    spring = np.subtract(FIRM_K, tool['joint_k'])*delta
    print(f'偏硬档目标 K {list(FIRM_K)}，D {list(FIRM_D)}。')
    if matches_project(tool['joint_k'], tool['joint_d']):
        print('B 臂 K/D 已匹配，无需写入。以下位姿检查单独判断。')
    print('目标减实测（°）', delta.round(5).tolist())
    print('若保持当前角度直接切至偏硬档，弹性力矩项估计变化（N·m）', spring.round(3).tolist())


def check_window(frames, *, firm=False):
    describe(frames)
    if firm:
        firm_report(frames[-1])
    guard = Monitor(firm=firm)
    window = StartWindow()
    index = None
    for fb in frames:
        current, _, row = guard.observe(fb)
        require(index is None or current == index, '采样期间刚度变化')
        index = current
        ready = window.add(*row)
    require(ready and frames[-1]['host_ns']-frames[0]['host_ns'] >= 800_000_000, '静止采样不足')
    name = '偏硬档' if firm else '项目默认值'
    print(f'只读复核通过，原值至{name}的进度 {index}%。未写参数。')
    return index


def passive_check(data, frames, *, firm=False):
    require(not any(data['control_publisher_counts'].values()), '还有控制程序发送动作')
    return check_window(frames, firm=firm)


def receiver_present():
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            if path.read_text().strip() == 'delta_ctrl_node':
                return True
        except (FileNotFoundError, ProcessLookupError):
            continue
    return False


def exclusive(stack):
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    lock = stack.enter_context(recording('sdk04.lock').open('a'))
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('SDK04 已被占用') from None
    require(not receiver_present(), 'receiver 仍在运行，请先用 check，只读通过后现场停 receiver')
    ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(ros.shutdown)
    node = ros.create_node('b_k_monitor', enable_rosout=False, start_parameter_services=False)
    stack.callback(node.destroy_node)

    def clear():
        require(ros.ok() and 'delta_ctrl_node' not in node.get_node_names() and
                not any(node.count_publishers(t) for t in (pair.FB, pair.POLICY, pair.TOPIC))
                and not node.count_subscribers(pair.TOPIC), '发现其他控制或反馈通道，停止')
    for _ in range(20):
        ros.spin_once(node, timeout_sec=.05)
        clear()
    return clear


def connect_feedback(stack):
    from ros2.arm_delta_cmd.arm_delta_cmd.sdk04 import Robot04, load_sdk
    root = PROJECT/'vendor/essential/teleop/tianji_v0408/readwait'
    require((root/'manifest.json').is_file(), '缺少 SDK 校验文件')
    robot = Robot04(load_sdk(root), feedback_timeout=.08)
    robot.allow_targets = False
    stack.callback(robot.release_robot)
    robot.connect('6.6.7.190')
    require(robot.sdk_version == robot.controller_version == '00040800', 'SDK 或控制器版本不符')
    return robot


def connect(stack):
    from ros2.arm_delta_cmd.arm_delta_cmd.sdk04 import Kinematics04
    robot = connect_feedback(stack)
    kine = Kinematics04(robot, 1)
    require(kine.remove_tool_kine(), '本地法兰模型初始化失败')
    return robot, kine


def snapshot(robot, kine):
    # Use the echo from the controller itself. No receiver reference exists in this process.
    tool = robot.load_tool(1)
    fb = robot.load_feedback(1)
    q, cmd = fb['q_deg'], fb['controller_cmd_deg']
    require(cmd is not None, '缺少右臂控制器目标回读')
    fb.update(arm='B', host_ns=time.time_ns(), controller_tool=tool,
              reference_joint_deg=cmd, tcp_pose=kine.fk(q), reference_tcp_pose=kine.fk(cmd),
              jacobian=kine.jacobian(q), jacobian_rows='v_m_per_rad,w_rad_per_rad')
    return fb


def direct_check(*, firm=False):
    """Explicit read-only SDK session when no receiver is running. Never open the hand."""
    require_hardware()
    with ExitStack() as stack:
        clear = exclusive(stack)
        robot, kine = connect(stack)
        time.sleep(.6)
        frames, sg = [], set()
        deadline = time.monotonic()+5.
        while time.monotonic() < deadline:
            clear()
            fb = snapshot(robot, kine)
            if frames:
                require(0 < fb['host_ns']-frames[-1]['host_ns'] < 100_000_000, '采样间断')
                require(fb['rt_frame'] > frames[-1]['rt_frame'], 'RT 帧未递增')
            frames.append(fb)
            sg.add(fb['controller_tool']['sg_frame'])
            if len(frames) >= 100 and len(sg) >= 3 and fb['host_ns']-frames[0]['host_ns'] >= 800_000_000:
                break
            time.sleep(.01)
        else:
            raise RuntimeError('未取得连续 RT 及三帧 SG')
    path = recording(f"b_k_check_{frames[-1]['host_ns']}.json")
    with path.open('x') as out:
        json.dump(frames, out, allow_nan=False)
    print(f'只读记录 {path}')
    return check_window(frames, firm=firm)


def backup(fb, frames, goal, *, firm=False):
    data = dict(schema='b-k-ramp-v1', arm='B', address='6.6.7.190', sg_frames=frames,
                before=fb, target_k=PROFILES[goal], reference_source='controller_cmd_deg')
    if firm:
        k, d = FIRM_PROFILES[goal]
        data.update(schema='b-kd-firm-v1', target_k=k, target_d=d)
    path = recording(f"b_k_ramp_{fb['host_ns']}.json")
    with path.open('x') as out:
        json.dump(data, out, ensure_ascii=False, allow_nan=False, indent=2)
        out.flush()
        os.fsync(out.fileno())
    require(json.loads(path.read_text()) == data, '备份回读失败')
    print(f'切换前备份 {path}')
    return path.with_suffix('.jsonl')


def buttons(pad, *, allow_release=False):
    held, pressed = hand.controls(pad)
    require(not Mapping().action(pad.axes).any() and all(pad.axes.get(i,-1.) < -.8 for i in (2,5)),
            '请回中并松开扳机')
    require((held | pressed) <= {RB} and (allow_release or not pad.rb_released), '已松开 RB 或触发其他按键')
    return held, pressed


@dataclass
class WriteStatus:
    attempted: bool = False
    verified: bool = False
    firm: bool = False

    def stopped(self):
        if not self.attempted:
            return '本次未调用关节参数写入接口。'
        if self.verified:
            return '关节参数已复核，退出时发生异常，请松开 RB 并核对状态。'
        check = 'firm-check-direct' if self.firm else 'check-direct'
        return f'已尝试写入，最终值未复核。请松开 RB，停止后续写入，不自动回滚。用 {check} 核对 K/D。'


def write_gains(robot, status, k, d=None):
    require(status.firm == (d is not None), '调参类型不匹配')
    arm = robot.module.FXObjType.OBJ_ARM1
    if status.firm:
        check_firm_range(k, d)
        require((k, d) in FIRM_PROFILES, '禁止写入未知 K/D')
        status.attempted = True
        return robot.native.runtime_set_joint_kd(arm, k, d)
    status.attempted = True
    return robot.native.runtime_set_joint_k(arm, k)


def switch(goal, status):
    require_hardware()
    require(sys.stdin.isatty(), '请由现场操作者在终端中运行')
    with ExitStack() as stack:
        clear = exclusive(stack)
        pair.network_check()
        hand.w.set_log_level('warn')
        _, states, diag = pair.open_right_hand(stack, observe_only=True)
        fingers = hand.position(states)
        clear()
        require(not receiver_present(), 'receiver 已启动，请停止切换')
        robot, kine = connect(stack)

        def read():
            time.sleep(.005)
            hand.status(diag, timeout=.04)
            require(np.max(abs(hand.position(states)-fingers)) < .02, '右手手型变化')
            clear()
            return snapshot(robot, kine)

        # Let initial SG feedback arrive before the first monitored window.
        time.sleep(.6)
        guard = Monitor(firm=status.firm)
        first = read()
        describe([first])
        guard.observe(first)
        fb, index, _ = stable(read, guard, expected=guard.last[2])
        if index == goal:
            print('已是目标刚度，未写入。')
            return
        if status.firm:
            token = 'FIRM' if goal == FULL else 'RESTOREKD'
            k, d = FIRM_PROFILES[goal]
            print(f'仅改 M6 Lite 750 B 臂 K {k}，D {d}。调参可能引起移动。')
        else:
            token = 'K6' if goal == FULL else 'RESTORE'
            print(f'仅改 B 臂 K 到 {PROFILES[goal]}，阻尼保持不变。调参可能引起移动。')
        require(input(f'确认双臂停稳、右手悬空失能、无接触、无人进入工作区、独立急停可用且无其他控制，'
                      f'输入 {token} 继续：').strip() == token, '已取消')
        pad = LinuxGamepad()
        stack.callback(pad.close)
        require(subprocess.run(['fuser','-s',pad.path]).returncode == 1, '手柄已被占用')
        require(buttons(pad) == (set(), set()), '先松开全部按键')
        fb, _, frames = stable(read, guard, expected=index)
        path = backup(fb, frames, goal, firm=status.firm)
        out = stack.enter_context(path.open('x'))

        def log(event, i):
            gains = dict(zip(('k','d'), FIRM_PROFILES[i])) if status.firm else dict(k=PROFILES[i])
            out.write(json.dumps(dict(time_ns=time.time_ns(), event=event, percent=i, **gains,
                                      rt=guard.last[0], sg=guard.last[1]))+'\n')
            out.flush()
            if event == 'confirmed':
                print(f'关节参数已回读 {i}%')

        def held():
            require(buttons(pad)[0] == {RB}, 'RB 已松开')

        def write_k(k, d=None):
            held()
            return write_gains(robot, status, k, d)

        print('就绪，单独按住 RB 到复核完成。松开停止后续写入。')
        deadline = time.monotonic()+30.
        while time.monotonic() < deadline:
            require(guard.observe(read())[0] == index, '等待时刚度变化')
            if buttons(pad) == ({RB}, {RB}):
                break
        else:
            raise RuntimeError('等待 RB 超时')
        require(not receiver_present(), 'receiver 已启动')
        # Do not write on a stale window if the operator paused or a stream stalled.
        def enabled_read():
            fb = read()
            held()
            return fb
        stable(enabled_read, guard, expected=index)
        ramp(read, write_k, held, log, guard, index, goal)
        status.verified = True
        if status.firm:
            print(f'复核完成，K {k}，D {d}。请松开 RB。未发送回位。')
        else:
            print(f'复核完成，K {PROFILES[goal]}，七轴 D 保持原值。请松开 RB。未发送回位。')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('check','check-direct','apply','restore','firm-check',
                                         'firm-check-direct','firm','firm-restore'), nargs='?', default='check')
    mode = parser.parse_args().mode
    require_hardware()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    status = WriteStatus(firm=mode.startswith('firm'))
    try:
        if status.firm:
            require(os.getenv('ROS_DOMAIN_ID') == '117' and
                    os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST', '请使用 arm_k.sh')
        if mode in ('check','firm-check'):
            print(f'仅订阅 receiver，切换前要求目标与实测位置差小于 {PAUSE_MM:g} mm。')
            def validate_frame(fb, prev, now):
                validate(fb, prev, now, radius=21. if status.firm else 100.)
            passive_check(*collect(validate_frame=validate_frame), firm=status.firm)
        elif mode in ('check-direct','firm-check-direct'):
            print(f'独占只读 B 臂，切换前要求位置差小于 {PAUSE_MM:g} mm。')
            direct_check(firm=status.firm)
        else:
            switch(FULL if mode in ('apply','firm') else 0, status)
    except (Exception, KeyboardInterrupt) as exc:
        msg = status.stopped()
        reason = str(exc) or '已中断'
        raise SystemExit(f'{reason}。{msg}') from None


if __name__ == '__main__':
    main()
