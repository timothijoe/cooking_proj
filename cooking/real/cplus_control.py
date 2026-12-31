"""Persistent, button-only B-arm position control. No automatic startup actions."""
import argparse
from contextlib import ExitStack, nullcontext
import json
import os
import signal
import time

import numpy as np

from ros2.arm_delta_cmd.arm_delta_cmd.cplus_control import RETURN, SURFACE_Y
from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_ENVELOPE
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import REPEAT_ROUNDS, LIVE_ENVELOPE
from cooking.sim2real.cplus_position import LIFT_TICKS
from . import cplus_once as walk, fingers_only as fingers, flat_home as home
from . import cplus_height as height
from . import omi_wrist_jog as jog, position_home as back, wuji_air as hand, wuji_pair as pair
from .receiver_preflight import inspect_receiver
from .hand_clearance import InsufficientHeight
from .resources import recording, require_hardware
from .wuji_air import require, RB

A, X, Y = fingers.PRESET_KEY, *hand.KEYS


class Arm(back.HomeArm):
    position_home = False
    position_combo = position_repeat = position_once = position_10 = True
    home_prefix = RETURN
    height_mode = manual_height = False
    orange = None

    def update(self, msg, info):
        # Local timestamp before decoding, on the same host clock as host_ns.
        callback_ns = time.time_ns()
        super().update(msg)
        self.data['sender_callback_ns'] = callback_ns
        # Diagnostic only. Middleware timestamps can be unavailable or zero.
        for name, field in (('source_timestamp','dds_source_ns'), ('received_timestamp','dds_received_ns')):
            self.data[field] = info.get(name) if isinstance(info,dict) else getattr(info,name,None)


def actions(arm, poses):
    """Only offer A at home or at the end of a whole exchange."""
    fb = arm.data
    jog.validate(arm, poses)
    require(fb.get('position_combo') and np.array_equal(fb['home_q_deg'],home.JOINTS)
            and np.linalg.norm(np.array(fb['envelope_anchor_mm'])-home.HOME[:3,3])<.05,
            '请核对常驻接收端与平掌悬停 01 存档')
    require(fb['combo_closed'], '上一个动作尚未停止下发')
    if arm.height_mode:
        return height.available(arm,poses)
    halves = fb['once_halves']
    done = halves//2
    if halves%2 or done>=REPEAT_ROUNDS:
        return False
    axis = -jog.forward(home.HOME)
    delta = poses[0,:3,3]-home.HOME[:3,3]
    if halves==0:
        return (np.linalg.norm(delta)<.09 and back.arrived(poses[0],fb['q_deg'])
                and np.max(abs(np.array(fb['reference_joint_deg'])-home.JOINTS))<.05)
    return (abs(delta@axis-5*done)<.45 and np.linalg.norm(delta-(delta@axis)*axis)<.5
            and home.error(poses[0])[2]<.12)


def save(task, kind):
    if getattr(task,'walk_rows',None):
        prefix = 'control_surface_x' if not getattr(task,'orange',None) else f'control_orange_{task.orange}_x'
        path = recording(f'{prefix}_{task.walk_rows[0]["host_ns"]}.json')
        with path.open('x') as out:
            json.dump(task.walk_rows,out,allow_nan=False)
        print('调高倒手记录',path,flush=True)
    if task.rows:
        path = recording(f'control_{kind}_{task.rows[0]["host_ns"]}.json')
        with path.open('x') as out:
            json.dump(task.rows,out,allow_nan=False)
        print('动作记录',path,flush=True)


class EarlyInput(RuntimeError):
    """A non-neutral input before any action was started."""


class Control:
    def __init__(self, arm, pad, device, states, diag):
        self.arm, self.pad = arm, pad
        self.device, self.states, self.diag = device, states, diag

    def preparation_buttons(self):
        # Only called with the hand disabled and before starting any motion.
        # OffCenter in an active task still propagates through its stop path.
        try:
            return fingers.guarded(self.pad)
        except fingers.OffCenter as exc:
            if not self.arm.manual_height:
                raise
            raise EarlyInput(str(exc)) from exc

    def ready(self):
        """Reject any queued inputs during preparation, including a brief RB release."""
        if self.preparation_buttons()!=(set(),set()):
            raise EarlyInput('动作准备期间只保持 RB')
        hand.status(self.diag)
        poses = self.arm.sample(.04)
        pair.start_sample(poses,self.arm.data,wrist_jog=True)
        return poses

    def preset(self):
        poses = self.ready()
        if not actions(self.arm,poses):
            if self.arm.orange and self.arm.data['once_halves'] >= 2*REPEAT_ROUNDS:
                print('已达累计退腕上限。先抬离，移开果实并确认路径净空后再高位 Y 回位。',flush=True)
                return
            if self.arm.manual_height:
                print('当前位置不能预摆。低位直接按住 ↑ 抬离，已到标准高度附近时按 Y 回位。',flush=True)
                return
            print('倒手未完成整轮、已达上限或偏离起点，请先单击 Y 回位。',flush=True)
            return
        task = height.Height(self.arm,poses,self.pad) if self.arm.height_mode else walk.Single(self.arm,poses)
        try:
            params = nullcontext()
            if self.arm.orange:
                from .orange_trial import trial_params
                self.ready()
                params = trial_params(self.device,self.diag,task)
            with params:
                fingers.trial(self.device,self.states,self.diag,self.pad,task,cplus=True,quick=True,
                              checked=hand.position(self.states),one_x=True,coupled=task,preset_requested=True)
        finally:
            save(task,'manual70' if self.arm.manual_height else 'height' if self.arm.height_mode else 'walk')

    def passive_jog(self, poses, sign):
        task = height.Height(self.arm,poses,self.pad,recovery=True)
        task.passive_sign = sign
        if task.at_limit(sign):
            if sign<0 and height.interrupted(self.arm.data):
                print('退距不在整轮终点。请先按 ↑ 抬至标准高度附近，再按 Y 回位。',flush=True)
            else:
                print('已到本方向边界，请松开方向键。',flush=True)
            return
        passive = hand.position(self.states)

        def poll():
            task()
            hand.status(self.diag,timeout=.04)
            q = hand.position(self.states)
            return (*fingers.guarded(self.pad),q)

        try:
            task.exchange(poll,None,passive)
        finally:
            save(task,'raise_only' if sign>0 else 'passive_down')

    def go_home(self):
        if self.arm.manual_height:
            poses = self.ready()
            if poses[0,1,3]-home.HOME[1,3]<-2.:
                print('当前较低，Y 不启动回位。保持 RB，直接按住 ↑ 抬离。',flush=True)
                return
        from tools.real.position_home_sim import preview
        # Called only after trial's finally has closed its publisher and
        # confirmed disable. Re-read the passive fingers before path sampling.
        hand.status(self.diag)
        self.arm.sample(.04)
        task = back.Return(self.arm,hand.position(self.states))
        tcp,ref = task.sample()
        if self.arm.height_mode and abs(tcp[1,3]-home.HOME[1,3])>2.:
            print('保持 RB，用十字键调至标准高度 ±2 mm 内，再单击 Y。' if self.arm.manual_height
                  else '请先按 A，用十字键调回标准高度 ±2 mm 内，再松开 RB 后重新按 RB + Y。')
            return
        print('平掌悬停 01。'+home.report(tcp),flush=True)
        if (not self.arm.data['once_halves'] and back.arrived(tcp,self.arm.data['q_deg'])
                and actions(self.arm,np.stack([tcp,ref]))):
            print('已回位，无需移动。',flush=True)
            return
        plan = preview(task.ref,ref,task.angles)
        print(f"回位预检 {plan['points']} 点，约 {plan['seconds']:.2f} 秒，"
              f"三指模型净空最低 {min(plan['pad_min_mm']):.1f} mm。",flush=True)
        self.ready()
        try:
            tcp = task.execute(self.pad,self.states,self.diag,requested=True)
            print('回位完成。'+home.report(tcp),flush=True)
        finally:
            save(task,'home')

    def wait_release(self, key):
        end = time.monotonic()+2.
        while time.monotonic()<end:
            self.arm.sample(.04)
            hand.status(self.diag)
            held,down = self.preparation_buttons()
            if self.arm.manual_height and (down or not held<={key}):
                raise EarlyInput('同时按了其他动作键')
            require(not down and held<={key}, '请单击并松开动作键')
            if not held:
                return
        if self.arm.manual_height:
            raise EarlyInput('动作键未松开')
        raise RuntimeError('动作键未松开，取消请求')

    def idle_hint(self, poses):
        y = poses[0,1,3]-home.HOME[1,3]
        if not self.arm.manual_height:
            print('保持 RB，单击 A 预摆或 Y 回位。'+
                  ('预摆完成后只用十字键上下。' if self.arm.height_mode else '预摆完成后可按 X。'),flush=True)
            return
        options = []
        if height.available(self.arm,poses):
            options.append('五指悬空时 A 原地预摆')
        up_only = height.interrupted(self.arm.data)
        options.append('↑ 抬离' if up_only else '↑↓ 手动调高，LB 换速')
        if abs(y)<=2.:
            options.append('确认净空后 Y 自动回位')
        print(f'高度 {y:+.2f} mm，手指失能。保持 RB，'+'，'.join(options)+'。',flush=True)

    def loop(self):
        manual = self.arm.manual_height
        print('常驻待命。按住 RB 操作，松开 RB 停发，Ctrl+C 退出。',flush=True)
        armed = neutral = ready = False
        while True:
            poses = self.arm.sample(.04)
            hand.status(self.diag)
            try:
                if manual:
                    held,down = fingers.buttons(self.pad,manual_idle=True)
                else:
                    held,down = fingers.buttons(self.pad)
                sign = height.direction(self.pad) if manual else 0
            except fingers.OffCenter as exc:
                if not self.arm.height_mode or (armed and not manual):
                    raise
                if armed:
                    print(f'{exc}。本次输入已取消。',flush=True)
                armed = neutral = ready = False
                continue
            if not armed:
                # Allow a simultaneous fresh chord, never a direction or button
                # already held before RB or left over from a previous request.
                armed = (neutral and RB in held and RB in down and not self.pad.rb_released
                         and (manual or held==down=={RB}))
                neutral = not (held or down) and sign==0
                if not armed:
                    if manual and RB in down:
                        print('请先松开 RB 和所有动作键、方向键，再按住 RB。',flush=True)
                    continue
                down = down-{RB}
                ready = bool(manual and (held-{RB} or down or sign))
            elif RB not in held or self.pad.rb_released or RB in down:
                armed = neutral = ready = False
                print('已停发。全部松键，再按住 RB。',flush=True)
                continue
            held = held-{RB}
            idle = self.arm.data['combo_closed'] and (not manual or
                    np.linalg.norm(poses[0,:3,3]-poses[1,:3,3])<.025)
            if not ready or not idle:
                ready = False
                if not held and not down and sign==0 and idle:
                    ready = True
                    self.idle_hint(poses)
                continue
            if not down and not held and sign==0:
                continue
            ready = False
            try:
                if manual and sign!=0:
                    if sign in (1,-1) and not (held or down):
                        self.passive_jog(poses,sign)
                    else:
                        print('本次输入冲突，松开方向键和动作键后重试。',flush=True)
                    continue
                if manual and down=={home.LB} and held<=down:
                    height.next_speed(self.arm)
                    continue
                if down not in ({A},{Y}) or not held<=down:
                    print('请先按 A 预摆，再按 X。一次只按一个动作键。' if manual else
                          '调高模式不接受 X。' if self.arm.height_mode else '请先按 A 预摆，再按 X 倒手。回位按 Y。',flush=True)
                    continue
                key = next(iter(down))
                self.wait_release(key)
                if key==A:
                    try:
                        self.preset()
                    except InsufficientHeight as exc:
                        if not self.arm.manual_height:
                            raise
                        print(f'预摆未通过，{exc} 可直接按住 ↑ 上移。',flush=True)
                    except walk.RequestHome:
                        self.wait_release(Y)
                        self.go_home()
                else:
                    self.go_home()
            except height.RearmHeight as exc:
                armed = neutral = ready = False
                print(f'{exc}。已停发并回待命。请松开所有按键，重新按住 RB。',flush=True)
            except EarlyInput as exc:
                ready = False
                if self.pad.rb_released or not self.pad.buttons.get(RB,False):
                    armed = neutral = False
                print(f'{exc}。已取消本次请求，请松开动作键。',flush=True)
            except fingers.ReleasedRB:
                armed = neutral = False
                print('已松开 RB，停止下发。全部松键后可重新按 RB。',flush=True)


def session(stack, run, *, lift_mm=3, fast_15=False, height_mode=False, manual_height=False, orange=None):
    height_mode = height_mode or manual_height
    require_hardware()
    require(os.getenv('ROS_DOMAIN_ID')=='117' and os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')=='LOCALHOST',
            '请使用 cplus_control.sh')
    if orange:
        require(orange in ('air','fruit') and manual_height and fast_15 and lift_mm==4,
                'V5-B 需要手动调高、4 mm、1.5 倍')
        if run and orange=='fruit':
            from .orange_trial import require_air
            require_air()
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    ros.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(ros.shutdown)
    node = ros.create_node('cplus_control',enable_rosout=False,start_parameter_services=False)
    stack.callback(node.destroy_node)
    inspect_receiver(pair.TOPIC,timeout=8.,require_connected=True,expected_manual_rate=10.,
                     expected_limits=(MANUAL_ENVELOPE if manual_height else LIVE_ENVELOPE,jog.CM_TIMEOUT),existing_node=node)
    arm = Arm(node,ros)
    arm.orange = orange
    arm.height_mode = height_mode
    arm.manual_height = manual_height
    if manual_height:
        arm.home_prefix = SURFACE_Y
        height.pad_heights(height.CPLUS_RAD,home.HOME)  # Load the mesh before sampling.
    arm.lift_mm = lift_mm
    arm.fast_15 = fast_15
    if orange:
        print(f'V5-B 弧形预摆，抬指 4 mm 快档。每次单击 X 后退 5 mm，从回位点累计最多 {REPEAT_ROUNDS} 轮。上 30、下 70 mm。')
        print(f'中指 S1 到位容差 {fingers.ORANGE_MIDDLE_S1_DEG:.1f}°，须连续稳定 0.5 秒完成 A 预摆。')
        print('沿用右手原 MIT 阻抗，20 关节 Kp 5、Kd 0.1，不写增益。松 RB 停发并请求失能。无测力、无自动接触停止。LB 切换 2、1、0.3 mm/s。')
    elif fast_15:
        print('X 悬空倒手目标 1.5 倍，腕部最高 7.15 mm/s，手指最高 27°/s。')
    if manual_height and not orange:
        print(f'手动调高和逐次 X。上 30、下 70 mm，抬指 {lift_mm} mm，每次 X 后退 5 mm，最多 10 轮。无接触检测或力控。')
        print('保持 RB 直接按 ↑↓，手指失能时下降保留模型余量。默认 2 mm/s，单击 LB 切换。')
    elif height_mode and not orange:
        print('独立悬空调高，标准高度上下各 30 mm，最高 2 mm/s。不检测接触，不接受 X。')
    elif not orange:
        print(f'倒手抬指目标 {lift_mm} mm，腕部每轮后退 5 mm。')
    jog.start_feedback(arm,'常驻预检',zt=False)
    if height_mode:
        require(arm.data.get('height70_v4' if manual_height else 'height_v1') is True,'当前 receiver 不支持调高，请停稳后重启常驻 receiver')
    pad = jog.open_pad(stack,'/dev/input/js0')
    pad.cplus = pad.cplus_repeat_buttons_only = True
    pair.network_check()
    device,states,diag = pair.open_right_hand(stack,observe_only=not run)
    angles = hand.position(states)
    poses = arm.sample(.04)
    print('距平掌悬停 01。'+home.report(poses[0]))
    preset_available = actions(arm,poses)
    if orange and not height.interrupted(arm.data):
        done = arm.data['once_halves']//2
        print(f'接收端已累计 {done}/{REPEAT_ROUNDS} 轮，剩余 {REPEAT_ROUNDS-done} 轮。重启手柄不会清零。')
    if manual_height:
        print(height.passive_down_status(arm.data,poses,angles))
    if preset_available:
        task = height.Height(arm,poses,pad) if height_mode else walk.Single(arm,poses)
        try:
            fingers.plan(angles,task(),cplus=True,quick=True,report=True,coupled=task.table,
                         tcp_y_mm=task.low_y,height_mode=height_mode,manual_preset=manual_height,orange=bool(orange))
        except InsufficientHeight as exc:
            if not manual_height or task.y >= -2.:
                raise
            # The A path remains blocked. The passive lift has no finger sweep.
            height.Height(arm,arm.sample(.04),pad,recovery=True)
            print(f'预摆未通过，{exc} 可直接按住 ↑ 上移。')
    elif manual_height and abs(poses[0,1,3]-home.HOME[1,3])<=2.:
        from tools.real.position_home_sim import preview
        print('已抬回高位，可单击 Y 自动回位。回位模型预检',preview(arm.data['reference_joint_deg'],poses[1],angles))
    elif manual_height:
        height.Height(arm,poses,pad,recovery=True)
        print('退距不在整轮终点，仅允许按住 RB + ↑ 抬离。' if height.interrupted(arm.data)
              else '手指失能，RB + ↑↓ 手动调高，下降保留模型余量。')
    else:
        print('请先用 Y 回位。')
    if not manual_height and not back.arrived(poses[0],arm.data['q_deg']) and (not height_mode or abs(poses[0,1,3]-home.HOME[1,3])<=2.):
        from tools.real.position_home_sim import preview
        print('回位模型预检',preview(arm.data['reference_joint_deg'],poses[1],angles))
    if run:
        token = 'HEIGHT' if height_mode else 'AXY'
        zone = '调高范围与回位全程净空、始终悬空' if height_mode else '倒手 50 mm 和回位全程净空'
        if manual_height:
            token = 'HEIGHTX'
            zone = 'A 预摆前五指悬空、与海绵间隙可见、逐轮确认后退 5 mm（累计最多 50 mm）和高位 Y 回位路径净空、只做悬空或轻触试验、无下压或夹挤'
        if orange:
            token = 'AIR' if orange=='air' else 'FRUIT'
            zone = ('橘子移出路径、全程悬空' if orange=='air' else
                    '已观察悬空试验正常、果实位置可见、只做轻触、不下压、不夹挤')
            zone += '、A 时手指悬空、逐轮确认后退 5 mm（累计最多 50 mm）和上移路径净空、Y 前果实已移开'
        print(f'右臂 B 和右手。确认负载、左手道具稳固、{zone}、人员离开、'
              f'无其他控制、独立急停和右手停止措施可用，输入 {token} 继续。',flush=True)
        require(input().strip()==token,'取消')
        arm.pub = node.create_publisher(Float64MultiArray,pair.TOPIC,1)
        end = time.monotonic()+4.
        while not arm.pub.get_subscription_count() and time.monotonic()<end:
            ros.spin_once(node,timeout_sec=.02)
        require(arm.pub.get_subscription_count()==1,'需要唯一常驻接收端')
        jog.start_feedback(arm,'确认后复核',zt=False)
    intervals = fingers.neutral_preflight(pad,arm.sample,states,diag,angles,True)
    require(max(intervals)<.04,'反馈节奏不足')
    if not run:
        print('常驻只读预检通过，未创建运动发布端。')
        return
    Control(arm,pad,device,states,diag).loop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['check','run'])
    parser.add_argument('--lift-mm',type=int,choices=tuple(LIFT_TICKS),default=None,
                        help='倒手时三指交替抬高的目标，默认 3 mm')
    parser.add_argument('--speed',choices=('1','1.5'),default='1',
                        help='仅 X 倒手的目标倍率，1.5 仅配合 --lift-mm 4')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--height-70',action='store_true',help='手动调高与逐次 X，默认抬指 4 mm，人工判断间隙')
    modes.add_argument('--height',action='store_true',help='独立悬空调高，A 后按住 RB 和十字键上下')
    parser.add_argument('--orange',choices=['air','fruit'],help='V5-B 弧形手型，逐次单击 X 进行悬空或橘子试验')
    args = parser.parse_args()
    if args.orange and not (args.height_70 and args.speed=='1.5'):
        parser.error('请用 bash tools/real/orange.sh 启动')
    if args.lift_mm is None:
        args.lift_mm = 4 if args.height_70 else 3
    if args.speed=='1.5' and args.lift_mm!=4:
        parser.error('1.5 倍目标档需要 --lift-mm 4')
    if args.height and (args.speed!='1' or args.lift_mm!=3):
        parser.error('调高模式不使用倒手参数')
    try:
        with ExitStack() as stack:
            session(stack,args.action=='run',lift_mm=args.lift_mm,fast_15=args.speed=='1.5',height_mode=args.height,
                    manual_height=args.height_70,**(dict(orange=args.orange) if args.orange else {}))
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt,EOFError,SystemExit) as exc:
        raise SystemExit(f'常驻控制退出，请松开按键并核对设备。{exc}') from None


if __name__=='__main__':
    main()
