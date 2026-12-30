#!/usr/bin/env python3
"""Direct gamepad -> circle_test-compatible mm/degree increments.

Preview by default. --execute publishes after Enter. Hold RB to move.
This migration supports the --no-gripper path only.
"""
import argparse
import math
from pathlib import Path
import sys
import time

from cooking.assets import PROJECT as PROJECT_ROOT
from cooking.real.resources import require_hardware
from cooking.real.gamepad_control import Mapping, BTN_TR, wire_action
from cooking.real.linux_gamepad import LinuxGamepad
from cooking.real.gamepad_home import GamepadHome, add_home_arguments
from cooking.real.gamepad_gripper import add_gripper_arguments, calibration_from_args, GamepadGripper
from cooking.real.sdk_action import OUTPUT_CONVENTIONS, format_action_trace


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('Must be finite and positive')
    return value


def command_details(pad, mapping, convention='legacy'):
    """Read once: both the original and final command describe the same tick."""
    if not pad.poll():
        mode, action = 'disconnected', [0.]*6
    elif not pad.buttons.get(BTN_TR, False):
        mode, action = 'idle', [0.]*6
    else:
        mode, action = 'human', mapping.action(pad.axes)
    return mode, action, wire_action(action, convention)


def command(pad, mapping, convention='legacy'):
    mode, _, data = command_details(pad, mapping, convention)
    return mode, data


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--execute', action='store_true')
    ap.add_argument('--topic', default='auto',
                    help='Manual receiver input; auto reads the receiver configuration before publishing')
    ap.add_argument('--output-convention', choices=OUTPUT_CONVENTIONS, default='legacy',
                    help='Final wire frame/rotation format; SDK preset requires FRAME_BASE')
    ap.add_argument('--device', default='/dev/input/js0')
    ap.add_argument('--rate', type=positive, default=10., help='Commands per second')
    ap.add_argument('--scale', type=positive, default=1., help='Multiplier for both speeds')
    ap.add_argument('--speed-mm-s', type=positive, default=10.)
    ap.add_argument('--rotation-deg-s', type=positive, default=10.)
    ap.add_argument('--deadzone', type=float, default=.15)
    ap.add_argument('--signs', type=int, nargs=6, default=[1]*6, metavar='SIGN')
    add_gripper_arguments(ap)
    ap.set_defaults(
        gripper_server='192.168.14.11:55551',
        gripper_sdk_root=PROJECT_ROOT / 'vendor/essential/teleop/optical_module_pu/source/OpticalModule_PU/daimon_stuff/dm_gripper_py',
        gripper_calibration=PROJECT_ROOT / 'tutorials/gripper_limits.json')
    ap.add_argument('--no-gripper', action='store_true',
                    help='Disable A/B gripper control; otherwise use the project gripper defaults')
    add_home_arguments(ap)
    ap.add_argument('--level-lock', action='store_true')
    ap.add_argument('--finger-cycle', choices=('three','thumb'))
    ap.add_argument('--step-hand', action='store_true')
    ap.add_argument('--z-step', action='store_true')
    ap.add_argument('--xbox-frames', action='store_true')
    return ap


def wait_receiver_match(ros, node, pub, topic, timeout=5.):
    """The preflight node and the actual publisher discover DDS peers separately."""
    from cooking.real.receiver_preflight import subscription_identity
    deadline = time.monotonic()+timeout
    while ros.ok():
        count = pub.get_subscription_count()
        endpoints = node.get_subscriptions_info_by_topic(topic)
        if count == 1 and len(endpoints) == 1 and subscription_identity(endpoints):
            return
        if count > 1 or len(endpoints) > 1 or time.monotonic() >= deadline:
            names = [e.node_namespace.rstrip('/')+'/'+e.node_name for e in endpoints]
            raise SystemExit(f'启动取消，{topic} 匹配订阅数 {count}，节点 {names}，需要唯一 /delta_ctrl_node')
        ros.spin_once(node, timeout_sec=.05)
    raise SystemExit('ROS 已关闭')


def main():
    ap = build_parser()
    args = ap.parse_args()
    if not args.no_gripper:
        ap.error('本次仅迁移无夹爪的 Xbox 路径，请使用 --no-gripper')
    if args.execute:
        require_hardware()
    if args.step_hand and not args.z_step:
        ap.error('--step-hand requires --z-step')
    gate = None
    if args.level_lock:
        if not (args.execute and args.xbox_frames and args.step_hand and args.finger_cycle and args.z_step):
            ap.error('调平需要 step-cycle-level')
        from cooking.real.xbox_hand_step import LevelGate
        gate = LevelGate()
    selector = None
    if args.xbox_frames:
        from cooking.real.xbox_frames import FrameSelector, NAMES
        if not args.no_gripper or args.output_convention != 'sdk-base-aligned' or args.rate != 10:
            ap.error('Xbox 切换要求关闭夹爪、SDK 轴序、10 Hz')
        if args.z_step:
            from cooking.real.xbox_step import StepSelector
            selector = StepSelector()
            print('单独按住 RB，回中后点 A 右移 Z+ 或 B 左移 Z-，固定基座系 5 mm。保持 RB，松 RB 取消。')
        else:
            selector = FrameSelector()
    elif args.z_step:
        ap.error('--z-step requires --xbox-frames')
    if args.no_gripper:
        args.gripper_server = None
    calibration = calibration_from_args(args, ap)
    if args.gripper_server:
        print(f'夹爪配置：{args.gripper_server}；A 闭合 / B 张开，无需 RB；'
              + ('SDK 控制将在开始后启用。' if args.execute else '仅预览，不连接夹爪。'), flush=True)
    else:
        print('夹爪已禁用（--no-gripper），A/B 不执行夹爪动作。', flush=True)
    try:
        mapping = Mapping(hz=args.rate, translation_m_s=args.speed_mm_s*args.scale/1000,
                          rotation_rad_s=math.radians(args.rotation_deg_s)*args.scale,
                          deadzone=args.deadzone, signs=tuple(args.signs))
    except ValueError as exc:
        ap.error(str(exc))
    if not gate:
        print(f'平移最大 {mapping.translation_m_s*1000:g} mm/s，'
          f'旋转最大 {math.degrees(mapping.rotation_rad_s):g} degree/s，{args.rate:g} Hz。')
    home_hint = ('单按回位键返回初始末端位姿' if args.home_button_alone
                 else 'RB+回位键返回初始末端位姿，松开 RB 取消')
    if selector and not gate:
        print(f'默认 BACK 1×，START 2×（{mapping.translation_m_s*2000:g} mm/s，'
              f'{math.degrees(mapping.rotation_rad_s)*2:g} °/s）。松开 RB 并回中后切档，断开手柄恢复 1×。')
        home_hint = '松开 RB 并回中后，A 本体 / B 法兰 / LB 右臂基座，切换后松键再按 RB；禁用回位'
    if gate:
        print('倒手单步约 3.25 秒，手动平移低档 6 mm/s、高档 10 mm/s。')
        print('圆盖法向按法兰 +X，桌面法向按基座 +Y，未标定。回中先按住 RB 再持续按 R3；松开任一键停止。调平复核后仅平移，右摇杆 XY、十字键上下 Z，旋转禁用。')
    else:
        print('按住 RB 移动；'+home_hint+'；右摇杆 XY，十字键上下 Z，左摇杆 Rx/Ry，十字键左右 Rz。')
    print('输出约定:', args.output_convention)
    if selector:
        print('本体轴按右臂安装角转换，法兰轴由接收端逐周期计算。')
    elif args.output_convention != 'legacy':
        print('SDK 输出为 [dx,dy,dz,dA,dB,dC]；接收端使用 FRAME_BASE=0 并核对 UserFrame。')
    else:
        print('每条命令：[dx,dy,dz,rx,ry,rz]，单位 mm/degree。')
    pad = LinuxGamepad(args.device)
    gripper = GamepadGripper(args, calibration, args.execute)
    hands = node = pub = ros = None
    try:
        if args.execute:
            from cooking.real.receiver_preflight import inspect_receiver
            try:
                if selector and args.topic != '/omi/xbox0408/frames_v1':
                    ap.error('需要新版双坐标接收端')
                route = inspect_receiver(args.topic, require_connected=True,
                                         expected_manual_rate=10. if selector else None)
            except ValueError as exc:
                ap.error(f'接收端预检失败：{exc}')
            args.topic = route['manual_topic']
            import rclpy as ros
            from std_msgs.msg import Float64MultiArray, MultiArrayDimension
            from rclpy.signals import SignalHandlerOptions
            # Keep the ROS context alive until our Ctrl+C cleanup sends zero.
            ros.init(signal_handler_options=SignalHandlerOptions.NO)
            node = ros.create_node('eef_gamepad_test')
            pub = node.create_publisher(Float64MultiArray, args.topic, 1)
            if args.z_step:
                import json
                from std_msgs.msg import String
                z_reading = None
                z_origin = None
                def receipt(msg):
                    nonlocal z_reading
                    fb = json.loads(msg.data)
                    if hands and hands.cycle:
                        hands.feedback = None
                        if abs(time.time_ns()-fb.get('host_ns',0)) > 300_000_000:
                            return
                    if fb.get('arm')!='B' or not fb.get('valid') or fb.get('frame')!='sdk_base':
                        return
                    if hands is not None and hands.cycle:
                        hands.feedback = (time.monotonic(),fb)
                    z_reading = fb['tcp_pose'][2][3]
                    if selector.tag and fb.get('z_step_done')==selector.tag and selector.finished!=selector.tag:
                        if z_origin is not None:
                            print(f'参考步距发送结束，此时实测基座 ΔZ {z_reading-z_origin:+.3f} mm',flush=True)
                        selector.finished=selector.tag
                node.create_subscription(String,'/tj/info/sdk_feedback',receipt,1)
            if args.step_hand:
                wait_receiver_match(ros,node,pub,args.topic)
            print('接收端已发现，发送话题:', args.topic,
                  '；请确认接收端选择的机械臂，并停止其他动作发布程序。')
            input('按回车开始；随后按住 RB 才移动，Ctrl+C 退出：')
        else:
            print('仅手柄预览，无 ROS 发布；加 --execute 发送。Ctrl+C 退出。')
        if args.step_hand:
            import signal
            from cooking.real.xbox_hand_step import HandSession
            def terminate(*_):
                raise KeyboardInterrupt
            signal.signal(signal.SIGTERM, terminate)
            hands = HandSession(args.execute, bool(args.finger_cycle), args.finger_cycle=='thumb')
            if pub is not None:
                wait_receiver_match(ros,node,pub,args.topic)
            hands.open()
            if gate:
                print('先回中，按住 RB 后再持续按下 R3 调平。复核通过后才能启用三指。',flush=True)
        gripper.start()
        home = GamepadHome(node, button_code=args.home_button_code,
                           require_rb=not args.home_button_alone)
        if not selector:
            print(f'返回触发键码={args.home_button_code}；按 X 核对“按下按钮”，'
                  '若键码不同，用 --home-button-code 指定。', flush=True)
        if args.execute and args.rate != 10.:
            print('回位要求 --rate 10；当前频率下禁用返回。')
        period = 1/args.rate
        previous, last_print = None, 0.
        previous_buttons, previous_status = None, None
        while ros is None or ros.ok():
            started = time.monotonic()
            if node is not None and hands and hands.cycle:
                ros.spin_once(node, timeout_sec=0.)
            if selector:
                prior = getattr(selector,'tag',None)
                connected = pad.poll()
                level_data = None
                if hands is None:
                    mode, original = selector.tick(pad, mapping, connected)
                else:
                    if pub is not None:
                        count = pub.get_subscription_count()
                        if count != 1:
                            raise RuntimeError(f'停止控制，右臂接收端匹配数 {count}，预期 1，话题 {args.topic}')
                    if gate:
                        if gate.state == 'locked' and not connected:
                            hands.stop.set()
                            raise RuntimeError('手柄断开，请重新启动调平模式')
                        level_data = gate.tick(pad,mapping,connected,hands.feedback,time.monotonic())
                    if level_data is not None:
                        mode, original = '调平 '+gate.state, [0.]*6
                    else:
                        mode, original = hands.tick(selector, pad, mapping, connected)
                if args.z_step and pub is not None and selector.tag and not prior:
                    z_origin = z_reading
                data = wire_action(original, args.output_convention)
                if gate:
                    data = gate.translation(data, boost=mode == 'human' and selector.speed == 1)
                if args.z_step and pub is None and selector.tag:
                    selector.finished=selector.tag
            else:
                mode, original, data = command_details(pad, mapping, args.output_convention)
            if node is not None and not (hands and hands.cycle):
                ros.spin_once(node, timeout_sec=0.)
            home_command = home.tick(mode != 'disconnected', pad.buttons) if not selector and args.rate == 10. else None
            convention = args.output_convention
            if home_command is not None:
                mode, original, data = home_command
                convention = 'sdk-base-aligned'
            if pub is not None:
                if node.count_publishers(args.topic) > 1:
                    raise RuntimeError('发现其他动作发布者，请先停止其他控制程序')
                msg = Float64MultiArray(data=data)
                if selector:
                    label = getattr(selector,'tag',None) or 'xbox:'+selector.frame
                    if gate and level_data is not None:
                        data = level_data
                        msg.data = data
                        label = 'xbox:base'
                    elif hands and hands.stop.is_set():
                        msg.data = [0.]*6
                        label = 'xbox:base'
                    elif hands and hands.walk and hands.walk.key and hands.walk.phase < 1:
                        label = hands.walk.tag
                    msg.layout.dim = [MultiArrayDimension(label=label, size=6, stride=6)]
                pub.publish(msg)
            gripper.tick(mode != 'disconnected', pad.buttons)
            pressed_buttons = sorted(k for k, v in pad.buttons.items() if v)
            if (mode != previous or started-last_print >= .5 or
                    pressed_buttons != previous_buttons or home.status != previous_status):
                if selector:
                    print(f'坐标系={NAMES["base" if getattr(selector,"tag",None) else selector.frame]} | 速度={selector.speed}× | 状态={mode} | '
                          + ('已发布' if pub is not None else '仅预览')
                          + f' | 指令(mm/度 ABC)={[round(v,5) for v in data]} | 按键={pressed_buttons}'
                          + (f' | {pad.error}' if mode == 'disconnected' else ''), flush=True)
                else:
                    print(format_action_trace(mode, original, convention, data, pub is not None)+
                      (f' | 坐标系={NAMES[selector.frame]}' if selector else f' | 返回={home.status}')+
                      f' | RB={bool(pad.buttons.get(BTN_TR, False))}'+
                      f' | X={bool(pad.buttons.get(args.home_button_code, False))}'+
                      f' | 按下按钮={pressed_buttons}'+
                      (f' | 错误={pad.error}' if mode == 'disconnected' else ''), flush=True)
                previous, last_print = mode, started
                previous_buttons, previous_status = pressed_buttons, home.status
            # No catch-up bursts and no enlarged delta after a scheduling delay.
            time.sleep(max(0., period-(time.monotonic()-started)))
    except KeyboardInterrupt:
        pass
    finally:
        if hands is not None:
            hands.stop.set()
        pad.close()
        try:
            if node is not None and ros.ok() and node.count_publishers(args.topic) == 1:
                stop=Float64MultiArray(data=[0.]*6)
                if selector:
                    stop.layout.dim=[MultiArrayDimension(label='xbox:base',size=6,stride=6)]
                pub.publish(stop)
        finally:
            if hands is not None:
                hands.close()
        if node is not None:
            node.destroy_node()
        if ros is not None and ros.ok():
            ros.shutdown()
        gripper.close()


if __name__ == '__main__':
    main()
