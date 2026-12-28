"""One joystick reader. The arm owns ROS, the worker owns hand motion."""
from contextlib import ExitStack
from threading import Event, Lock, Thread
from time import monotonic
from types import SimpleNamespace

from cooking.real.gamepad_control import BTN_TR as RB
from cooking.real import wuji_jog as jog


class Released(Exception):
    pass


class HandSession:
    def __init__(self, execute, cycle=False, thumb=False):
        self.cycle = cycle
        self.thumb = thumb
        self.feedback = None
        self.walk = None
        self.execute = execute
        self.stack = ExitStack()
        self.lock = Lock()
        self.stop, self.ready = Event(), Event()
        self.stop.set()
        self.worker = self.error = None
        self.used = dict.fromkeys(jog.GROUP, 0)
        self.neutral = False

    def open(self):
        print('仅悬空无接触。松开所有按键并回中，单独按住 RB 等三指就绪。'
              'X 食指 / Y 中指和无名指。' +
              ('先 X 后 Y，各先抬腕 1.625 mm、再右移 2.5 mm、最后落下。换位指抬高目标 8 mm，落下后下探 2 mm 再回位，未控力。仅悬空，确认安装 Rx(180°)，基座 +Y 朝上、+Z 向右。' if self.cycle else '每键本次启动最多两次。'))
        if self.thumb:
            print('拇指也将使能，每半步小幅跟随。')
        if self.execute:
            from cooking.real import wuji_pair as pair
            from cooking.real.wuji_combo import Combo
            pair.network_check()
            self.h, self.states, self.diag = pair.open_right_hand(self.stack)
            self.combo = Combo()
            self.combo.used = self.used

    def tick(self, selector, pad, mapping, connected):
        if self.error:
            raise self.error
        held = {k for k, v in pad.buttons.items() if v}
        down = {k for k, v, init in pad.button_events if v and not init}
        released = any(k == RB and not v for k, v, _ in pad.button_events)
        centered = not mapping.action(pad.axes).any()
        if not connected or RB not in held or released:
            self.stop.set()
            self.neutral = connected and centered and not (held or down)
            return selector.tick(pad, mapping, connected)
        fb = None
        if self.cycle and self.execute:
            if not self.feedback or monotonic()-self.feedback[0] > .3:
                raise RuntimeError('缺少新鲜右臂反馈')
            fb = self.feedback[1]
            if not fb.get('walk_v2') or not fb.get('control_armed') or fb.get('control_fault'):
                raise RuntimeError('请检查并重启新版 xbox0408 接收端')
        fresh, self.neutral = self.neutral, False
        if self.stop.is_set():
            if (not fresh or held != down or held != {RB} or not centered
                    or (self.worker and self.worker.is_alive())):
                return selector.cancel()
            if self.cycle:
                if self.execute:
                    from cooking.real.wuji_pair import pose
                    pose(fb)
                from cooking.real.wuji_cycle import Walk
                import numpy as np
                r = np.asarray(fb['tcp_pose'])[:3,:3] if fb else np.eye(3)
                self.walk = Walk(self.execute,r)
            self.stop.clear()
            self.ready.clear()
            self.stamp = monotonic()
            self.held, self.pressed = set(), set()
            self.edges = jog.Edges()
            self.busy_until = 0.
            if self.execute:
                self.worker = Thread(target=self.run, name='wuji-xy')
                self.worker.start()
            else:
                self.ready.set()
                print('仅预览，模拟三指就绪')
        if not self.ready.is_set() and (not centered or (held | down) - {RB}):
            self.stop.set()
            return selector.cancel()
        # StepSelector cancels a pending tag on unrelated buttons.
        arm_pad = SimpleNamespace(
            axes=pad.axes,
            buttons={k:v for k,v in pad.buttons.items() if k not in jog.GROUP},
            button_events=[e for e in pad.button_events if e[0] not in jog.GROUP])
        mode, action = selector.tick(arm_pad, mapping, connected)
        if mode == 'release' or self.stop.is_set():
            self.stop.set()
            return selector.cancel()
        now = monotonic()
        with self.lock:
            self.stamp = now
            self.held = held & jog.GROUP.keys()
            if not self.cycle:
                self.pressed.update(down & jog.GROUP.keys())
        if not self.ready.is_set():
            return '等待三指就绪', action
        if self.cycle:
            fingers = down & jog.GROUP.keys()
            if (self.walk.key or fingers) and (selector.tag or not centered or
                    (held|down)-{RB,*jog.GROUP}):
                self.stop.set()
                return selector.cancel()
            step = self.walk.tick(self.held, fingers, now, fb)
            if step is not None:
                return step
            return mode, action
        if not self.execute:
            key = self.edges.read(self.held, self.pressed, now < self.busy_until)
            self.pressed.clear()
            if key:
                if self.used[key] < 2:
                    self.used[key] += 1
                    self.busy_until = now + 1.8
                    print('仅预览', jog.LABEL[key], '5 mm', self.used[key], '/ 2')
                else:
                    print(jog.LABEL[key], '无剩余行程')
        return mode, action

    def poll(self):
        with self.lock:
            if self.stop.is_set():
                raise Released()
            if monotonic() - self.stamp > .25:
                raise RuntimeError('手柄更新超时')
            pressed, self.pressed = self.pressed, set()
            return self.held | {RB}, pressed

    def run(self):
        try:
            self.drive()
        except Released:
            pass
        except BaseException as exc:
            self.error = exc
        finally:
            self.stop.set()
            self.ready.clear()

    def drive(self):
        from cooking.real import wuji_pair as p
        h, s, d = self.h, self.states, self.diag
        p.hand.status(d)
        q = p.hand.position(s)
        self.combo.cycle, self.combo.thumb = self.cycle, self.thumb
        mask = self.combo.mask = [1]*16+[0]*4 if self.thumb else p.MASK
        joints = slice(0 if self.thumb else 4,16)
        if self.cycle:
            from cooking.real import wuji_cycle
            self.combo.walk = self.walk
            try:
                paths = wuji_cycle.paths(q,self.walk.rotation,self.thumb)
            except ValueError as exc:
                print(f'倒手规划未通过，本轮未使能。{exc}。松开全部按键并回中后可重新检查。',flush=True)
                return
        else:
            paths = jog.paths(q, p.Plan)
        self.poll()
        p.hand.status(d)
        p.require(max(abs(p.hand.position(s)-q)) < .01, '规划期间手指姿态改变')
        pub = h.joint_command().publish()

        def send(target):
            if self.stop.is_set():
                raise Released()
            pub.send([p.w.JointCommand(float(a), 0., 0.) for a in target])

        try:
            self.poll()
            send(q)
            h.enable(joints=mask)
            self.poll()
            if self.thumb:
                p.hand.status(d, True, mask=mask)
            else:
                p.hand.status(d, True)
            p.require(max(abs(p.hand.position(s)[joints]-q[joints])) < .04, '使能后手指偏差过大')
            send(q)
            self.ready.set()
            self.combo._fingers(None, paths, q.copy(), s, d, self.poll, send,
                                None, None, self.stop)
        finally:
            self.stop.set()
            try:
                h.disable(joints=mask)
                p.hand.status(d)
                print('已确认右手失能。继续操作请松开所有键、摇杆回中后重新按住 RB。', flush=True)
            except BaseException:
                print('未确认失能，请使用独立硬件停止措施！', flush=True)
                h.emergency_stop()
                raise
            finally:
                pub.close()

    def close(self):
        self.stop.set()
        if self.worker and self.worker.ident is not None:
            self.worker.join()
        self.stack.close()
        if self.error:
            raise self.error


class LevelGate:
    """Before hand enable, return SDK wire commands. None hands over to translation."""
    def __init__(self):
        self.state = 'reset'
        self.task = None
        self.origin = None
        self.budget = .8  # total nominal mm requested across holds
        self.last_report = -1.

    def tick(self, pad, mapping, connected, feedback, now):
        from cooking.real.wuji_combo import LevelHold, R3
        zero = [0.]*6
        held = {k for k,v in pad.buttons.items() if v}
        down = {k for k,v,init in pad.button_events if v and not init}
        released = any(not v and k in (RB,R3) for k,v,_ in pad.button_events)
        neutral = not mapping.action(pad.axes).any()
        if self.state == 'stopped':
            return zero
        if not connected:
            self.state = 'reset'
            return zero
        if self.state == 'locked':
            return None
        if self.state in ('reset','settle'):
            if not held and not down and neutral:
                if self.state == 'settle':
                    if now-self.finished < .6:
                        return zero
                    from cooking.real.wrist_level import level
                    angle,pose = level(self.sample(feedback,now),[0,1,0])
                    if self.drift_stop(pose[:3,3]):
                        return zero
                    if angle <= .25:
                        self.state = 'locked'
                        print(f'复核倾角 {angle:.3f}°，已禁用旋转。重新按 RB 等三指就绪。',flush=True)
                        return None
                    print(f'复核倾角 {angle:.3f}°，需重新调平。',flush=True)
                self.state = 'ready'
            return zero
        if released or not neutral or (held|down)-{RB,R3}:
            self.state = 'reset'
            return zero
        if self.state == 'ready':
            if held == down == {RB}:
                self.state = 'armed'
            elif held or down:
                self.state = 'reset'
            return zero
        if self.state == 'armed':
            if held == {RB} and not down:
                return zero
            if held != {RB,R3} or down != {R3}:
                self.state = 'reset'
                return zero
            self.task = LevelHold()
            self.state = 'level'
        elif held != {RB,R3} or down:
            self.state = 'reset'
            return zero
        import numpy as np
        fb = self.sample(feedback,now)
        pos = np.asarray(fb['tcp_pose'],float)[:3,3]
        if self.origin is None:
            self.origin = pos.copy()
        if self.drift_stop(pos):
            return zero
        if self.task.origin is None:
            data = self.task.command(fb,now)
            self.task.origin = self.origin.copy()
        else:
            data = self.task.command(fb,now)
        error = self.origin-pos
        distance = np.linalg.norm(error)
        if now-self.last_report >= .5:
            angle = np.degrees(np.arccos(np.clip(fb['tcp_pose'][1][0],-1,1)))
            print(f'调平倾角 {angle:.3f}°，法兰中心漂移 {distance:.3f} mm',flush=True)
            self.last_report = now
        # Only correct while actively rotating. Never chase a stationary target.
        if any(data[3:]) and distance > .1 and self.budget > 0:
            step = min(.02, self.budget, .08*(distance-.1))
            data[:3] = (error*(step/distance)).tolist()
            self.budget -= step
        if self.task.done:
            self.state = 'settle'
            self.finished = now
            print('请松开 RB 和 R3 并回中，等待复核。',flush=True)
        return data

    def drift_stop(self, pos):
        import numpy as np
        drift = np.linalg.norm(pos-self.origin)
        if not np.isfinite(drift) or drift >= 1.:
            self.state = 'stopped'
            print(f'调平停止，法兰中心漂移 {drift:.3f} mm，限值 1 mm。松开按键，Ctrl+C 退出并检查。',flush=True)
            return True
        return False

    def translation(self, data):
        return list(data[:3])+[0.]*3 if self.state == 'locked' else [0.]*6

    @staticmethod
    def sample(feedback,now):
        from time import time_ns
        if feedback and 0 <= now-feedback[0] < .3:
            fb=feedback[1]
            if (fb.get('valid') and fb.get('control_armed') and not fb.get('control_fault')
                    and 0 <= time_ns()-fb.get('host_ns',0) < 300_000_000):
                return fb
        raise RuntimeError('调平停止，缺少有效右臂反馈')
