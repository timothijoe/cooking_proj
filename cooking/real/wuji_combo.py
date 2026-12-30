"""Continuous Xbox input and independent finger steps on one joystick."""
import threading
import time
import numpy as np
from cooking.real import wuji_air as hand
from cooking.real import wuji_jog as jog
from cooking.real.wuji_air import RB, require
from cooking.real.gamepad_control import Mapping, wire_action
from cooking.real.xbox_frames import FrameSelector, NAMES


from cooking.real.wrist_level import (
    START_DELAY_S, TIMEOUT_S, TOLERANCE_DEG, drift_reason, level, level_blocker, step_degrees,
)

R3 = 318


class LevelHold:
    """Base-frame rotation only. A fresh press is required after completion."""
    def __init__(self, *, continuous=False):
        self.continuous = continuous
        self.origin = None
        self.done = False

    def command(self, feedback, now):
        zero = [0.]*6
        if self.done:
            return zero
        up = np.array([0.,1.,0.])
        angle, pose = level(feedback, up)
        x = np.asarray(feedback['tcp_pose'])[:3,0]
        reason = level_blocker(angle, x@up > 0)
        if reason:
            raise RuntimeError(reason)
        if self.origin is None:
            self.origin = pose[:3,3].copy()
            self.begin = self.mark = now
            self.best = self.initial = angle
            print(f'圆盖调平，起始倾角 {angle:.3f}°，保持 RB+R3',flush=True)
        require(now-self.begin<TIMEOUT_S, f'调平超时，当前倾角 {angle:.3f}°')
        reason = drift_reason(pose[:3,3]-self.origin, continuous=self.continuous)
        if reason:
            raise RuntimeError(reason)
        require(angle<self.best+.2, '调平角度反向增大')
        if angle<=TOLERANCE_DEG:
            self.done=True
            print(f'进入调平容差，倾角 {angle:.3f}°，已请求停止，请松开 R3',flush=True)
            return zero
        if angle<self.best-.05:
            self.best,self.mark=angle,now
        require(now-self.mark<2., '调平无进展')
        if now-self.begin<START_DELAY_S:
            return zero
        axis=np.cross(x,up)
        step=np.deg2rad(step_degrees(angle))
        return wire_action(np.r_[np.zeros(3),axis*step/np.linalg.norm(axis)],'sdk-base-aligned')


class Combo:
    def __init__(self, enable_level=False):
        self.enable_level=enable_level
        self.selector = FrameSelector()
        self.mapping = Mapping(hz=10., translation_m_s=.005, rotation_rad_s=np.deg2rad(2))
        self.used = {key: 0 for key in jog.GROUP}

    def neutral(self, pad):
        return not self.mapping.action(pad.axes).any()

    def wait(self, pad, arm, diag):
        self.selector.ready = False
        print('当前',NAMES[self.selector.frame],self.selector.speed,'×，X/Y 剩余次数', [2-n for n in self.used.values()], flush=True)
        print('松开全部按键并回中。A 本体 / B 法兰 / LB 右臂基座，BACK 1× / START 2×。单独按住 RB，等三指就绪。', flush=True)
        while True:
            held, pressed = hand.controls(pad)
            old = self.selector.frame, self.selector.speed
            mode, _ = self.selector.tick(pad, self.mapping, True)
            if old != (self.selector.frame, self.selector.speed):
                print(NAMES[self.selector.frame], self.selector.speed, '×', flush=True)
            if (mode == 'human' and held == pressed == {RB} and
                    not pad.rb_released and self.neutral(pad)):
                return
            if held or pressed:
                self.selector.ready = False
            arm.sample()
            hand.status(diag)

    def output(self, pad):
        mode, action = self.selector.tick(pad, self.mapping, True)
        require(mode == 'human', '切换坐标或速度前请松开 RB 并回中')
        data = wire_action(action, 'sdk-base-aligned')
        require(np.isfinite(data).all(), '手柄数据无效')
        return list(data)

    def publish(self, arm, data):
        arm.msg.layout.dim[0].label = 'xbox:' + self.selector.frame
        arm.msg.data = data
        arm.pub.publish(arm.msg)

    def drive(self, pad, arm, paths, target, states, diag, poll, send, check_arm):
        # The main thread alone reads evdev and owns the hand SDK.
        # The ROS thread consumes only the latest stick sample, never a queue.
        stop = threading.Event()
        lock = threading.Lock()
        latest = [time.monotonic(), [0.]*6, False]
        errors = []

        def arm_loop():
            try:
                self._arm(arm, check_arm, latest, lock, stop)
            except BaseException as exc:
                errors.append(exc)
                stop.set()
            finally:
                try:
                    self.publish(arm, [0.]*6)
                except BaseException as exc:
                    errors.append(exc)
                    stop.set()

        worker = threading.Thread(target=arm_loop, name='combo-arm')
        worker.start()
        try:
            self._fingers(pad, paths, target, states, diag, poll, send, latest, lock, stop)
        finally:
            stop.set()
            worker.join()
            if errors:
                raise errors[0]

    def _fingers(self, pad, paths, target, states, diag, poll, send, latest, lock, stop):
        cycle = getattr(self, 'cycle', False)
        thumb = getattr(self, 'thumb', False)
        joints = slice(0 if thumb else 4,16)
        if cycle:
            from cooking.real import wuji_cycle
        edges = jog.Edges()
        leveling = False
        if self.enable_level:
            print('右臂基座 1×，回中后持续按 RB+R3 调平，松开任一键停止。',flush=True)
        active = stable = None
        last = time.monotonic()
        print('右摇杆 XY，十字键上下 Z，左摇杆 Rx/Ry，十字键左右 Rz。按住 RB 持续操作，松开停止，Ctrl+C 退出。', flush=True)
        print(('四指已就绪，含拇指。' if thumb else '三指已就绪。')+'保持 RB，摇杆移动，X 食指 / Y 中指和无名指各 5 mm。松 RB 停止并失能。', flush=True)
        if cycle:
            print('回中后先 X 后 Y，腕随每步右移和抬落，收尾时可提前按住下一键，保持至换位开始，松开取消。',flush=True)
        while not stop.is_set():
            poll_held, presses = poll()
            if thumb:
                hand.status(diag, True, .04, self.mask)
            else:
                hand.status(diag, True, .04)
            actual = hand.position(states)
            if stop.is_set():
                return
            now = time.monotonic()
            require(now-last < .1, '组合控制周期超时')
            last = now
            error = np.max(abs(actual[joints]-target[joints]))
            if cycle and self.walk.key is not None and not self.walk.settled:
                if self.walk.stats is None:
                    self.walk.stats = wuji_cycle.StepStats(self.walk.key, self.walk.started)
                self.walk.stats.sample(actual[joints]-target[joints], joints.start)
            require(error < .04, '三指跟踪偏差超限')
            held, more = poll()
            key = edges.read((held|poll_held)-{RB}, presses|more, active is not None)
            if cycle:
                key = self.walk.key if not self.walk.settled and active is None else None
            if key == R3:
                require(self.enable_level and self.selector.frame=='base' and self.selector.speed==1,
                        '调平需 COMBO LEVEL、右臂基座和 1×')
                leveling = True
                key = None
            if leveling:
                require(self.neutral(pad) and (held|poll_held|presses|more)<={RB,R3},
                        '调平期间请回中且勿按其他键')
                leveling = R3 in held
            if key is not None:
                if not cycle and (self.used[key] >= 2 or not paths[key]):
                    print(jog.LABEL[key], '无剩余行程', flush=True)
                else:
                    active = key
                    path = paths[key] if cycle else paths[key].pop(0)
                    self.used[key] += 1
                    began = now
                    stable = None
                    print(jog.LABEL[key], '开始', flush=True)
            if active is not None:
                require(now-began < (5. if cycle else 3.), '手指寸动超时')
                reached = (wuji_cycle.interpolate(target, path, self.walk.finger_phase(now)) if cycle else
                           jog.interpolate(target, active, path, now-began))
                if reached and np.max(abs(actual[joints]-target[joints])) < .025:
                    if stable is None:
                        stable = now
                    if now-stable >= .3:
                        if cycle:
                            self.walk.stats.report(now, '完成')
                        else:
                            print(jog.LABEL[active], '完成', flush=True)
                        active = None
                        if cycle:
                            self.walk.settled = True
                else:
                    stable = None
            if latest is not None:
                data = self.output(pad)
            if stop.is_set():
                return
            send(target)
            require(time.monotonic()-last < .04, '手指发送超时')
            if latest is not None:
                with lock:
                    latest[:] = now, data, leveling
            time.sleep(.005)


    def _arm(self, arm, check_arm, latest, lock, stop):
        next_send = last = time.monotonic()
        moving = paused = False
        task = None
        while not stop.is_set():
            added = check_arm()
            if stop.is_set():
                return
            now = time.monotonic()
            require(now-last < .1, '机械臂反馈周期超时')
            last = now
            with lock:
                stamp, data, leveling = latest
            require(now-stamp < .04, '手柄或手指线程更新超时')
            if leveling:
                require(not paused and added<.60, '调平跟踪偏差过大，停止')
                if task is None:
                    task=LevelHold()
                data=task.command(arm.data,now)
            elif task is not None:
                task=None
                data=[0.]*6
            # Keep the hard trip in check_arm. Never restart on a held stick.
            if added >= .60 and not paused:
                paused = True
                report_at = now+1.
                print(f'手臂暂停，新增偏差 {added:.3f} mm。摇杆和十字键回中，等待恢复。', flush=True)
            if paused:
                if added <= .30 and not any(data):
                    paused = False
                    print('偏差已恢复，可重新操作摇杆', flush=True)
                elif now >= report_at:
                    reason = '已回中，等待偏差降至 0.30 mm 以内' if not any(data) else '请将摇杆和十字键回中'
                    print(f'手臂仍暂停，新增偏差 {added:.3f} mm，{reason}', flush=True)
                    report_at = now+1.
                data = [0.]*6
            elif added > .25:
                gain = (.60-added)/.35
                data = [v*gain for v in data]
            # Receiver interprets each message as a velocity scaled by 10 Hz.
            # Send neutral immediately, without waiting for the next period.
            if now >= next_send or (moving and not any(data)):
                if stop.is_set():
                    return
                self.publish(arm, data)
                moving = any(data)
                next_send = now+.1
