"""Supervised, free-space B-arm and right hand exchanges in position mode."""
import argparse
from contextlib import ExitStack
import json
import os
import signal
import time

import numpy as np

from cooking.sim2real.cplus_position import Exchange, HALF, DT, MOVE, LIFT_TICKS, fast_strokes, ramp_speed
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import REPEAT_ROUNDS, REPEAT_MM, LIVE_ENVELOPE, LIVE_GUARD
from . import fingers_only as fingers, omi_wrist_jog as jog, wuji_pair as pair, wuji_air as hand
from .arm_response import feedback_snapshot
from .cplus_gait import paths
from .flat_home import error as home_error
from .resources import recording, require_hardware
from .receiver_preflight import inspect_receiver
from .wuji_air import require

X = fingers.KEYS[0]
FIXED = np.r_[0:4,16:20]


class RequestHome(Exception):
    """Leave the X wait loop and verify hand disable before moving the arm."""


def check_feedback_age(fb, now_ns, previous, reason):
    """Report a rejected frame separately. It must never become a motion sample."""
    stamp = fb['host_ns']
    age = now_ns - stamp
    if 0 <= age < 30_000_000:
        return
    detail = (f"{reason}，帧 {fb.get('rt_frame')}，host_ns={stamp}，"
              f"帧龄 {age/1e6:.3f} ms，要求 0 ≤ 帧龄 < 30 ms")
    callback = fb.get('sender_callback_ns')
    if callback is not None:
        detail += (f'，接收端打戳到手柄回调 {(callback-stamp)/1e6:.3f} ms'
                   f'，回调到检查 {(now_ns-callback)/1e6:.3f} ms')
        src, rx = fb.get('dds_source_ns'), fb.get('dds_received_ns')
        if src and rx and stamp <= src <= rx <= callback:
            detail += (f'（打戳到发布 {(src-stamp)/1e6:.3f} ms，'
                       f'DDS 传递 {(rx-src)/1e6:.3f} ms，接收到回调 {(callback-rx)/1e6:.3f} ms）')
    if previous:
        detail += (f"，上条轨迹帧 {previous['rt_frame']}，"
                   f"两帧时间戳差 {(stamp-previous['host_ns'])/1e6:.3f} ms")
    raise RuntimeError(detail)


class Single:
    def __init__(self, arm, poses, *, prepared=None):
        self.arm = arm
        self.repeat = arm.position_repeat
        self.rounds = REPEAT_ROUNDS if self.repeat else 1
        self.surface = getattr(arm,'manual_height',False)
        require(self.surface == (prepared is not None),'调高联动需要预先校验的手指轨迹')
        self.completed = 0
        self.offset = 0.
        self.initial = poses.copy()
        self.rest = poses[:,:3,3].copy()
        self.anchor = np.asarray(arm.data['envelope_anchor_mm'],float).copy()
        self.axis = -jog.forward(poses[0])
        self.combo = getattr(arm,'position_combo',False)
        if self.combo:
            halves = arm.data['once_halves']
            require(arm.data['combo_closed'] and halves%2==0 and 0<=halves<2*self.rounds,
                    '上轮中断或已满十轮，请先用 Y 回位')
            self.completed = halves//2
            self.offset = (poses[0,:3,3]-self.anchor)@self.axis
            if self.surface:
                # Measure this exchange from the settled wrist, excluding earlier vertical drift.
                self.initial[:,:3,3] = poses[0,:3,3]-self.offset*self.axis
            else:
                self.initial[:,:3,3] = self.anchor
            require(abs(self.offset-5*self.completed)<.5,'当前位置不在已完成轮次终点，请先用 Y 回位')
        self.tcp = poses[0]
        self.low_y = self.tcp[1,3]-1.
        self.started = False
        self.rows = []
        self.tag = None
        self.stopped = -1
        self.speed = 0.
        self.task = None
        self.check(poses)
        if self.surface:
            self.lift_mm = arm.lift_mm
            self.table,self.strokes,axis = prepared
            require(np.linalg.norm(axis-self.axis)<.004,'手腕方向与预摆计划不符')
            end = poses[:,:3,3]+(REPEAT_MM-self.offset)*self.axis
            require(np.linalg.norm(end-self.anchor,axis=1).max()<self.arm.data['envelope_radius_mm']-1.,
                    '累计倒手终点超出调高联动范围')
            return
        if self.repeat:
            end = poses[:,:3,3]+(REPEAT_MM-5*self.completed)*self.axis
            require(np.linalg.norm(end-self.anchor,axis=1).max()<LIVE_GUARD,
                    '预计终点超出逐次联动范围')
        else:
            jog.bounds(arm, poses, self.axis, 5.)
        self.lift_mm = getattr(arm,'lift_mm',3) if self.combo else 3
        self.table, peak = paths(5.,rotation=self.tcp[:3,:3],back=self.axis,lift_mm=self.lift_mm)
        self.strokes = None
        if self.combo and getattr(arm,'fast_15',False):
            require(self.repeat and self.lift_mm==4, '1.5 倍目标档仅用于常驻 4 mm')
            self.strokes = fast_strokes(self.table)
            print('4 mm 快档，目标 1.5 倍。抬落各为食指 180 ms、中指和无名指 190 ms。'
                  '每轮退 5 mm，最多十轮。实际用时随反馈变化。')
        elif self.repeat:
            ms = round(1000*DT*LIFT_TICKS[self.lift_mm])
            print(f'逐次联动，最多 {self.rounds} 轮，累计后退 {5*self.rounds} mm。'
                  f'抬高 {self.lift_mm} mm，每次抬指、落指名义 {ms} ms。')
        _, distance, angle = home_error(self.tcp)
        print(f'右腕距「平掌悬停 01」位置差 {distance:.2f} mm，朝向差 {angle:.2f}°。'
              '每轮五指回到 C+，右臂保留退距。')
        print('B 臂每轮水平后退 ΔXYZ', (5*self.axis).round(3), 'mm。')
        print('起点',self.tcp[:3,3].round(3),'mm，最远预计终点',(self.tcp[:3,3]+5*(self.rounds-self.completed)*self.axis).round(3),
              f'mm，倒手最大关节变化 {peak:.2f}°。')

    def check(self, poses):
        fb = self.arm.data
        jog.validate(self.arm,poses)
        require(fb.get('position_once') is True and fb.get('position_repeat',False) is self.repeat
                and np.array_equal(self.anchor,fb['envelope_anchor_mm']),
                '请核对 C+ 接收端版本和启动锚点')
        self.checked_ns = time.time_ns()
        check_feedback_age(fb, self.checked_ns, self.rows[-1] if self.rows else None, '右臂反馈延迟过大')
        if self.surface:
            require(np.linalg.norm((self.initial[0,:3,3]-self.anchor)[[0,2]])<.5
                    and np.max(abs(poses[:,1,3]-self.initial[0,1,3]))<.25,'手动倒手高度或锚点异常')
        else:
            require(np.linalg.norm(self.initial[0,:3,3]-self.anchor)<.1, '请用刚启动的联动接收端')
        delta = poses[:,:3,3]-self.initial[0,:3,3]
        self.positions = poses[:,:3,3].copy()
        total = delta@self.axis
        self.actual,self.ref = total-self.offset
        require(-.12 < min(total) and max(total)<5*self.rounds+.1,'累计退距超界')
        self.gap = np.linalg.norm(poses[1,:3,3]-poses[0,:3,3])
        require(self.gap<.65 and np.linalg.norm(pair.controller_offset(fb))<.65,'腕部跟踪差过大')
        require(np.linalg.norm(poses[:,:3,:3]-self.initial[0,:3,:3],axis=(1,2)).max()<.0037,
                '右腕朝向改变')
        require(np.linalg.norm(delta-np.outer(total,self.axis),axis=1).max()<.6,
                '腕部偏离水平路径')
        self.tcp = poses[0]
        if not self.started:
            require(fb.get('once_halves')==2*self.completed and max(abs(self.actual),abs(self.ref))<.1
                    and np.linalg.norm(self.positions-self.rest,axis=1).max()<.1 and self.gap<.025,
                    '接收端计数异常或腕部未保持本轮起点')
            pair.start_sample(poses,fb,wrist_jog=True)
        else:
            stage = self.task.stage
            require(stage <= fb['once_halves']-2*self.completed <= stage+1, '接收端半步计数异常')
            require(stage*HALF-.12 < min(self.actual,self.ref) and
                    max(self.actual,self.ref)<(stage+1)*HALF+.10, '手腕反向或超程')
            if self.task.tick <= self.task.lift:
                require(abs(self.actual-stage*HALF)<.08 and abs(self.ref-stage*HALF)<.08,
                        '抬指时腕部发生移动')
            if self.task.phase > 80.:
                require(abs(self.actual-(stage+1)*HALF)<.08 and self.gap<.06,
                        '落指时腕部未保持到位')

    def __call__(self):
        poses = self.arm.sample(.04)
        self.check(poses)
        return self.tcp[:3,:3]

    def drive(self, now, dt):
        """Track the simulated reference with fresh, speed-bounded receiver heartbeats."""
        t = self.task
        if t.tick <= t.lift or self.stopped == t.stage:
            return 0.
        if self.tag != t.stage:
            self.tag = t.stage
            # Receiver travel is capped independently from each half's first
            # reference. Never try to recover first-half residual in the second.
            self.end = min((t.stage+1)*HALF,self.ref+HALF)
            self.arm.trigger_ns = time.monotonic_ns()
            self.arm.jog_vector = self.axis
            self.speed = .15
            self.half_start = self.actual
            self.last_progress = now
            self.mark = self.actual
            return self.speed
        left = self.end-self.ref
        if left <= .012:
            self.stopped = t.stage
            return 0.
        if self.actual-self.mark >= .025:
            self.mark, self.last_progress = self.actual, now
        require(now-self.last_progress < .65,'腕部未持续跟随')
        fb = self.arm.data
        echo = np.max(abs(np.subtract(fb['controller_cmd_deg'],fb['reference_joint_deg'])))
        if self.strokes is not None:
            # Accelerate only on controller acknowledgement. Stop on missing
            # measured motion before reaching the receiver's 0.63 mm lead cap.
            require(self.ref-self.half_start < .50 or self.actual-self.half_start >= .025,
                    '快档腕部起步未跟随，取消本轮')
            confirmed = fb.get('position_bootstrap') is False and echo < .005
            self.speed = ramp_speed(self.speed,dt,left,confirmed)
            return self.speed
        following = not fb.get('position_bootstrap') and echo < .005 and self.actual-t.stage*HALF >= .1
        u = min(1.,(t.tick-t.lift)/MOVE)
        desired = HALF*30*u*u*(1-u)**2/(MOVE*DT) + 12*(t.reference-self.ref)
        self.speed = min(7.33 if following else 1., self.speed+50*min(dt,.01),
                         max(.15,desired),np.sqrt(100*left),left/.075)
        return self.speed

    def exchange(self, poll, send, target):
        try:
            while self.completed < self.rounds:
                if self.one_press(poll,send,target) is False:
                    print('等待超时，退出五指使能并回到待命。',flush=True)
                    return
                self.finish_round()
                print(f'第 {self.completed} 轮完成，实退 {self.actual:.3f} mm，累计 {self.offset:.3f} mm，五指已回 C+。',flush=True)
            print('已达到本次轮数上限，正在退出右手使能。',flush=True)
        except fingers.ReleasedRB:
            if not self.repeat or self.combo:
                raise
            print(f'RB 已松开，已完成 {self.completed} 轮，取消剩余动作，正在退出右手使能。',flush=True)

    def finish_round(self):
        # Update the local starting distance, never the original height or global line.
        self.completed += 1
        self.offset += self.actual
        self.rest = self.positions.copy()
        self.started = False

    def one_press(self, poll, send, target):
        limits = fingers.settle_limits(True, True, orange=bool(getattr(self.arm, "orange", False)))
        self.task = t = Exchange(self.table,quick=self.repeat,lift_mm=self.lift_mm,strokes=self.strokes)
        self.tag = None
        self.stopped = -1
        lift_wait = None
        if self.surface:
            label = f'第 {self.completed+1}/{self.rounds} 轮'
            print(f'{label}，保持 RB，松开 X 和十字键。本轮后退 5 mm。',flush=True)
        elif self.combo:
            print(f'第 {self.completed+1}/{self.rounds} 轮就绪。保持 RB，单击 X 倒手或 Y 失能回位。',flush=True)
        elif self.repeat:
            print(f'第 {self.completed+1}/{self.rounds} 轮就绪。保持 RB，松开 X 后重新单击。松开 RB 退出。',flush=True)
        else:
            print('单轮就绪。保持 RB，单击并松开 X。手腕同步后退 5 mm，完成后退出。',flush=True)
        ready = False
        last = time.monotonic()
        deadline = last+15.
        if self.surface:
            # Height.exchange already consumed this X edge at a stationary sample.
            self.started = True
            started_at = last
            deadline = last+7.
            t.update(True,False,self.actual)
            t.update(True,True,self.actual)
        credit = 0.
        try:
            while True:
                held,down,q = poll()
                now = time.monotonic()
                dt,last = now-last,now
                if self.combo and not self.started:
                    if now>=deadline:
                        return False
                    if ready and down=={fingers.KEYS[1]} and held<=down:
                        raise RequestHome
                require(0 < dt < .04 and now < deadline,'联动周期或等待超时')
                require(held <= {X} and down <= {X},'联动期间只允许 RB 和单次 X')
                check_feedback_age(self.arm.data, time.time_ns(), self.rows[-1] if self.rows else None, '腕部反馈过期')
                error = abs(q-target)
                require(np.max(error)<.04 and np.max(abs(q-self.table[0,0]))<np.deg2rad(8.),
                        '三指跟踪偏差过大。'+fingers.joint_error(q,target,slice(None)))
                require(np.all(error[FIXED]<limits[FIXED]), '拇指或小指偏离 C+')
                if not self.started:
                    require(np.all(error<limits),'等待 X 时手型偏离 C+')
                    if self.repeat and not ready and (held or down):
                        # A held or queued X must never start the next exchange.
                        send(target)
                        continue
                    if not (held or down):
                        ready = True
                    if not down:
                        require(not held, '请先松开 X')
                        send(target)
                        continue
                    require(ready,'X 按下过早')
                    self.started = True
                    started_at = now
                    deadline = started_at+7.
                    t.update(True,False,self.actual)
                    t.update(True,True,self.actual)
                else:
                    if not self.repeat:
                        require(not down,'重复按 X，取消本轮')
                        require(not held or t.stage==0 and t.tick<t.lift+MOVE,'请单击后松开 X')
                    # Discard missed cycles. A full half-step must settle before handover.
                    credit += min(.01,dt)
                    count = min(2,int(credit/DT))
                    credit -= count*DT
                    for substep in range(count):
                        # Do not move the wrist until the raised group catches up.
                        if self.repeat and t.tick==t.lift:
                            if (not np.all(abs(q-self.table[t.stage,20]) < limits)
                                    or (self.strokes is not None and np.max(abs(t.hand-target))>=.001)):
                                if lift_wait is None:
                                    lift_wait = now
                                require(now-lift_wait<.35,'抬指未到位，取消本段腕部移动')
                                break
                            lift_wait = None
                        settled = (self.stopped == t.stage and self.gap < .045
                                   and np.all(abs(q-t.hand) < limits)
                                   and np.max(abs(t.hand-target))<.001)
                        t.update(True,False,self.actual,0. if settled else 1.,fresh=substep==0)
                        if t.cycles:
                            break
                if t.tick > t.lift and self.tag != t.stage:
                    require(np.all(abs(q-self.table[t.stage,20]) < limits),
                            '抬指未到位，取消本段腕部移动')
                    print(('食指' if not t.stage else '中指和无名指')+
                          '换位，腕部后退 2.5 mm，保持 RB。',flush=True)
                speed = self.drive(now,dt)
                # A single common interpolation factor preserves coordinated finger motion.
                change = t.hand-target
                limit = min(fingers.QUICK_MAX_STEP,np.deg2rad(27.)*min(.01,dt))
                target += change*min(1.,limit/max(1e-12,np.max(abs(change))))
                require(np.max(abs(t.hand-target))<.012,'手指未跟上换位进度')
                send(target)
                if self.tag is not None:
                    require(time.monotonic()-now<.015, '手指发送耗时过长')
                    self.arm.publish(speed)
                self.rows.append(dict(feedback_snapshot(self.arm.data),phase=t.phase,half=t.stage+1,
                                      sender_callback_ns=self.arm.data.get('sender_callback_ns'),
                                      dds_source_ns=self.arm.data.get('dds_source_ns'),
                                      dds_received_ns=self.arm.data.get('dds_received_ns'),
                                      sender_checked_ns=self.checked_ns,
                                      cycle=self.completed+1,lift_mm=self.lift_mm,lift_ticks=t.lift,
                                      speed_profile='fast-1.5' if self.strokes is not None else 'standard',
                                      total_mm=float(self.offset+self.actual),
                                      wrist_mm=float(self.actual),speed_mm_s=float(speed),
                                      hand_rad=q.tolist(),hand_target_rad=target.tolist()))
                if t.cycles:
                    require(self.arm.data['once_halves']==2*(self.completed+1) and np.all(abs(q-self.table[0,0])<limits)
                            and abs(self.actual-5.)<.06 and self.gap<.045,'单轮终点复核失败')
                    if self.strokes is not None:
                        print(f'4 mm 快档本轮用时 {now-started_at:.2f} 秒。',flush=True)
                    return
        finally:
            if self.tag is not None:
                self.arm.publish(0.)


def session(stack, run, *, repeat=False):
    entry = "cplus_repeat.sh" if repeat else "cplus_once.sh"
    require_hardware()
    require(os.environ.get('ROS_DOMAIN_ID')=='117' and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')=='LOCALHOST',
            f'请使用 {entry}')
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    ros.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(ros.shutdown)
    node = ros.create_node('cplus_once',enable_rosout=False,start_parameter_services=False)
    stack.callback(node.destroy_node)
    try:
        inspect_receiver(pair.TOPIC,timeout=8.,require_connected=True,expected_manual_rate=10.,
                         expected_limits=(LIVE_ENVELOPE if repeat else pair.RADIUS,jog.CM_TIMEOUT),existing_node=node)
    except ValueError as exc:
        raise RuntimeError(f'{exc}。请核对终端 1 使用 {entry} receiver') from None
    arm = jog.RightArm(node,ros)
    arm.position_repeat = repeat
    arm.position_jog = arm.position_10 = arm.position_once = True
    jog.start_feedback(arm,'右臂只读预检',zt=False)
    task = Single(arm,pair.pose(arm.data,position=True))
    pad = jog.open_pad(stack,'/dev/input/js0')
    pad.cplus = True
    pad.cplus_repeat_buttons_only = repeat
    pair.network_check()
    h,states,diag = pair.open_right_hand(stack,observe_only=not run)
    angles = hand.position(states)
    fingers.plan(angles,task(),cplus=True,quick=True,report=True,coupled=task.table,tcp_y_mm=task.low_y)
    if run:
        token = f'PAIR{REPEAT_MM:g}' if repeat else 'PAIR5'
        print(f'仅右臂和右手悬空，最多后退 {5*task.rounds} mm。确认双臂静止、左手道具稳固、右手空载、'
              '全程净空、人员离开、无其他控制、独立急停和手部停止措施可用。',flush=True)
        print(f'请在本终端输入 {token} 并回车继续。',flush=True)
        require(input().strip()==token,'取消')
        arm.pub = node.create_publisher(Float64MultiArray,pair.TOPIC,1)
        end = time.monotonic()+4.
        while arm.pub.get_subscription_count()==0 and time.monotonic()<end:
            ros.spin_once(node,timeout_sec=.02)
        require(arm.pub.get_subscription_count()==1,'需要唯一右臂接收端')
        jog.start_feedback(arm,'确认后复核',zt=False)
    intervals = fingers.neutral_preflight(pad,task,states,diag,angles,True)
    require(max(intervals)<.04 and np.mean(intervals)/np.mean(np.minimum(intervals,.01))<1.5,
            '反馈节奏不足，未使能')
    if not run:
        print('联动只读预检通过，未创建运动发布端，右手未使能。')
        return
    try:
        fingers.trial(h,states,diag,pad,task,cplus=True,quick=True,checked=angles,one_x=True,coupled=task)
    finally:
        if task.rows:
            prefix = 'cplus_repeat' if repeat else 'cplus_once'
            path = recording(f'{prefix}_{task.rows[0]["host_ns"]}.json')
            with path.open('x') as out:
                json.dump(task.rows,out,allow_nan=False)
            print('联动记录',path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['check','run'])
    parser.add_argument('--repeat',action='store_true')
    args = parser.parse_args()
    try:
        with ExitStack() as stack:
            session(stack,args.action=='run',repeat=args.repeat)
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt,SystemExit) as exc:
        raise SystemExit(f'联动退出，请松开按键并核对右臂和右手。{exc}') from None


if __name__=='__main__':
    main()
