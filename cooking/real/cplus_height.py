"""Hold-to-run B wrist height jog with operator-triggered exchanges."""
import time
import numpy as np

from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import (
    HEIGHT, MANUAL_HEIGHT, DOWN_MM, LIMIT_MM, SPEED_MM_S, LEAD_MM, RAISE_TO_MM, inside, in_lane, station)
from . import fingers_only as fingers, flat_home as home, omi_wrist_jog as jog, wuji_pair as pair
from .arm_response import feedback_snapshot
from . import cplus_once as walk
from .gamepad_control import ABS_HAT0X, ABS_HAT0Y
from .hand_clearance import check_sweep, pad_heights, passive_clearance, PRESET_RESERVE_MM
from .poses.cplus import CPLUS_RAD
from . import orange_profile
from .wuji_air import require


SPEEDS = (2., 1., .3)
FORWARD = jog.forward(home.HOME)[[0,2]]


def next_speed(arm):
    arm.speed_index = (getattr(arm,'speed_index',0)+1)%len(SPEEDS)
    print(f'手动调高速度 {SPEEDS[arm.speed_index]:g} mm/s',flush=True)
    return arm.speed_index


def interrupted(fb):
    return bool(fb['once_halves']%2 or fb.get('surface_interrupted',False))


def passive_down_status(fb,poses,q):
    """Explain the same descent limits used while the operator holds down."""
    if interrupted(fb):
        return '↓ 不可用，退距不在整轮终点。请先上移至标准高度附近，再按 Y 回位。'
    if poses[1,1,3]-home.HOME[1,3]<=-DOWN_MM+.20:
        return '↓ 不可用，已到下降边界。'
    gap = passive_clearance(q,poses[0,:3,:3],min(poses[:,1,3])-.5)
    if gap<=PRESET_RESERVE_MM:
        return f'↓ 不可用，手指失能时模型净空 {gap:.1f} mm，需大于 {PRESET_RESERVE_MM:g} mm。可按 ↑ 抬离。'
    return f'失能下调预检通过，模型净空 {gap:.1f} mm，保留 {PRESET_RESERVE_MM:g} mm。现场间隙未测量。'


def available(arm, poses, *, recovery=False):
    fb = arm.data
    manual = getattr(arm,'manual_height',False)
    require(fb.get('height70_v4' if manual else 'height_v1') is True, '请停稳后更新并重启常驻 receiver，当前版本不支持调高')
    if manual and recovery:
        return fb['combo_closed'] and all(in_lane(p[:3,3],FORWARD) and home.error(p)[2]<.12 for p in poses)
    halves = fb['once_halves']
    if not fb['combo_closed'] or not all(home.error(p)[2]<.12 for p in poses):
        return False
    if not manual:
        return not halves and all(inside(p[:3,3]) for p in poses)
    goal = orange_profile.goal() if getattr(arm,'orange',False) else CPLUS_RAD
    return (not interrupted(fb) and 0<=halves<2*walk.REPEAT_ROUNDS
            and all(station(p[:3,3],FORWARD)==halves//2 and
                    pad_heights(goal,p).min()>=PRESET_RESERVE_MM+.5 for p in poses))


def direction(pad):
    value = pad.axes.get(ABS_HAT0Y)
    side = pad.axes.get(ABS_HAT0X)
    require(value in (-1.,0.,1.) and side in (-1.,0.,1.), '方向键反馈无效')
    if side:
        return None  # Cancel the hold, never project a diagonal onto vertical.
    # A release and re-press in the same poll must still interrupt travel.
    for axis,v,initial in getattr(pad,'hat_events',()):
        if initial or (axis==ABS_HAT0X and v) or (axis==ABS_HAT0Y and v!=value):
            return None
    return -int(value)


class RearmHeight(RuntimeError):
    """Discard an invalid recovery request and require a fresh RB press."""


class Height:
    orange = None

    def __init__(self, arm, poses, pad, *, recovery=False):
        self.manual = getattr(arm,'manual_height',False)
        self.orange = getattr(arm,'orange',None)
        self.orange_complete = False
        self.goal = orange_profile.goal() if self.orange else np.asarray(CPLUS_RAD)
        self.recovery = recovery
        self.manual_preset = self.manual and not recovery
        self.walk = None
        self.series = None
        self.completed = arm.data['once_halves']//2 if self.manual else 0
        self.passive_sign = 0
        self.walk_rows = []
        self.speed_index = getattr(arm,'speed_index',0)
        if recovery:
            require(self.manual,'手指失能调高需要手动档')
        self.prefix = MANUAL_HEIGHT if self.manual else HEIGHT
        require(available(arm,poses,recovery=recovery),'请先在待命状态用 Y 回平掌悬停 01')
        self.arm,self.pad = arm,pad
        self.table = np.tile(self.goal,(2,101,1))
        # The preset sweep only occurs at the current wrist height.
        self.low_y = poses[0,1,3]-.5
        self.start = poses[0,:3,3].copy()
        self.active = False
        self.rows = []
        self.tag = None
        self.check(poses)
        if self.recovery:
            return
        if not self.manual:
            _,clearance = check_sweep(np.broadcast_to(CPLUS_RAD,(3,101,20)),self.tcp[:3,:3],
                                      tcp_y_mm=home.HOME[1,3]-LIMIT_MM-.5)
            print(f'C+ 在 −30 mm 处的模型净空下界 {clearance:.1f} mm，未测量现场距离。')
        else:
            axis = -jog.forward(self.tcp)
            self.table,_ = walk.paths(5.,rotation=self.tcp[:3,:3],back=axis,lift_mm=arm.lift_mm)
            if self.orange:
                require(arm.lift_mm==4 and arm.fast_15,'V5-B 只允许 4 mm 快档')
                self.table += orange_profile.preset_delta()
            strokes = walk.fast_strokes(self.table) if arm.fast_15 else None
            self.prepared = self.table,strokes,axis
            print('原地预摆将按当前手型逐指检查。请确认五指悬空，全程净空。')

    def check(self, poses):
        fb = self.arm.data
        jog.validate(self.arm,poses)
        require(fb.get('height70_v4' if self.manual else 'height_v1') and (self.recovery or fb['once_halves']==2*self.completed)
                and np.linalg.norm(np.array(fb['envelope_anchor_mm'])-home.HOME[:3,3])<.05
                and 0<=time.time_ns()-fb['host_ns']<30_000_000, '调高反馈异常或过期')
        require(all((in_lane(p[:3,3],FORWARD) if self.manual
                     else inside(p[:3,3],self.manual)) and home.error(p)[2]<.15 for p in poses),
                '上下平移超出范围或腕部朝向变化')
        self.gap = np.linalg.norm(poses[1,:3,3]-poses[0,:3,3])
        require(self.gap<LEAD_MM and np.linalg.norm(pair.controller_offset(fb))<LEAD_MM,
                '上下平移跟踪异常')
        if not self.active:
            pair.start_sample(poses,fb,wrist_jog=True)
            require(fb['combo_closed'] and np.linalg.norm(poses[0,:3,3]-self.start)<.1,
                    '预摆期间手腕移动')
        self.y,self.ref = poses[:,1,3]-home.HOME[1,3]
        self.tcp = poses[0]

    def __call__(self):
        if self.walk is not None:
            return self.walk()
        self.check(self.arm.sample(.04))
        return self.tcp[:3,:3]

    def publish(self, velocity):
        now = time.monotonic_ns()
        if velocity:
            require(0<=time.time_ns()-self.arm.data['host_ns']<30_000_000
                    and abs(velocity)<=SPEED_MM_S,'调高指令超速或反馈过期')
        msg = self.arm.msg
        msg.layout.dim[0].label = f'{self.prefix}{self.tag}:{now}'
        msg.data = [0.,float(velocity)/10.,0.,0.,0.,0.]
        self.arm.pub.publish(msg)

    def stop(self):
        if self.tag is not None:
            self.publish(0.)
            self.tag = None

    def at_limit(self, sign):
        if self.recovery and interrupted(self.arm.data) and sign<0:
            return True
        if not self.orange and (self.completed or self.recovery) and sign>0:
            return self.ref >= RAISE_TO_MM-.20
        limit = DOWN_MM if self.manual and sign < 0 else LIMIT_MM
        return sign*self.ref >= limit-.20

    def can_walk(self):
        return (self.manual and not self.recovery
                and self.completed < walk.REPEAT_ROUNDS
                and station(self.tcp[:3,3],FORWARD)==self.completed)

    def one_exchange(self, poll, send, target):
        fb = self.arm.data
        poses = np.array([fb['tcp_pose'],fb['reference_tcp_pose']])
        require(self.tag is None and fb['combo_closed'] and self.gap<.025
                and self.can_walk() and fb['once_halves']==2*self.completed
                and np.allclose(target,self.goal,rtol=0,atol=1e-10),'倒手起步未就绪')
        if self.series is None:
            self.series = walk.Single(self.arm,poses,prepared=self.prepared)
            self.series.rows = self.walk_rows
        else:
            self.series.check(poses)
        self.walk = self.series
        self.pad.height_active = self.pad.height_speed_button = False
        try:
            if self.orange:
                # An interrupted later press must not inherit a completed trial.
                self.orange_complete = False
            self.walk.one_press(poll,send,target)
            self.walk.finish_round()
            self.completed = self.walk.completed
            print(f'第 {self.completed} 轮完成，实退 {self.walk.actual:.3f} mm，累计 {self.walk.offset:.3f} mm。'
                  '五指已回到 C+。',flush=True)
            if self.orange:
                self.orange_complete = True
                if self.completed < walk.REPEAT_ROUNDS:
                    print(f'还可倒手 {walk.REPEAT_ROUNDS-self.completed} 轮。保持 RB，松开 X，停稳后可用 ↑↓ 调高。等 X 就绪后再单击。'
                          '结束时按 ↑ 抬离，悬空后松开 RB。',flush=True)
                else:
                    print('已达累计退腕上限。停稳后仍可用 ↑↓ 调高。结束时按 ↑ 抬离，悬空后松开 RB，等待失能和原阻抗复核。',flush=True)
            elif self.can_walk():
                print('保持 RB，松开 X，等 X 就绪后再单击。可直接按 ↑↓ 调高，停稳后继续。',flush=True)
            else:
                print('本组已满，请按十字键上抬离，停稳后按 Y 回位。',flush=True)
        finally:
            self.walk = None
            self.pad.height_active = self.pad.height_speed_button = True

    def check_input(self, held, down, dt):
        allowed = ({home.LB} if self.recovery else {home.LB,walk.X,fingers.PRESET_KEY,fingers.KEYS[1]}) if self.manual else set()
        unexpected = (held | down) - allowed
        if 0 < dt < .04 and not unexpected:
            return
        names = {fingers.PRESET_KEY:'A',walk.X:'X',fingers.KEYS[1]:'Y',home.LB:'LB'}
        keys = '+'.join(names.get(k,str(k)) for k in sorted(held | down)) or '无'
        mode = '手指失能调高' if self.recovery else 'C+ 调高'
        active = self.tag is not None
        if not 0 < dt < .04:
            reason = f'控制周期异常 {dt*1000:.2f} ms，要求小于 40 ms'
        else:
            reason = f'当前不接受该按键，控制周期 {dt*1000:.2f} ms'
        detail = (f'{mode}，{reason}，RB 外的动作键 {keys}，'
                  f'高度 {self.y:+.2f} mm，正在点动 {int(active)}')
        # Only a passive hand can return to standby here. An active watchdog
        # violation must still terminate the session via exchange's finally.
        if self.recovery and (0 < dt < .04 or
                (dt >= .04 and not active and self.arm.data['combo_closed'] and self.gap<.025)):
            raise RearmHeight(detail)
        raise RuntimeError(detail)

    def exchange(self, poll, send, target):
        if self.recovery:
            require(send is None,'失能调高禁止手指指令')
        else:
            require(np.array_equal(target,self.goal),'调高前手指目标未到 C+')
        self.active = self.pad.height_active = True
        limits = fingers.settle_limits(True,True,orange=bool(self.orange))
        ready = self.recovery
        steady = None
        notified = False
        self.pad.height_speed_button = self.manual
        if self.manual and not self.recovery:
            print(f'当前 {SPEEDS[self.speed_index]:g} mm/s。LB 换速，X 单轮，Y 高位回位。',flush=True)
        last = time.monotonic()
        if not self.recovery:
            print(f'C+ 调高就绪。相对平掌悬停 01 为 {self.y:+.2f} mm。保持 RB，按住十字键上或下慢移，'
              '松方向键停发腕部动作，换向前先松开。松 RB 退出五指使能。',flush=True)
        try:
            while True:
                held,down,q = poll()
                now = time.monotonic()
                dt,last = now-last,now
                if self.recovery:
                    require(np.max(abs(q-target))<np.deg2rad(2.),'调高时被动手型变化过大')
                else:
                    require(np.all(abs(q-self.goal)<limits),'调高时五指偏离 C+')
                fb = self.arm.data
                sign = direction(self.pad)
                if self.recovery and (held or down) and 0 < dt < .04:
                    self.stop()
                    print('已停发。保持 RB，松开方向键和动作键后再操作。',flush=True)
                    return
                self.check_input(held,down,dt)
                if sign is None and (ready or self.tag is not None):
                    self.stop()
                    ready = False
                    print('十字键横向或输入变化，已暂停调高。完全松开十字键，等停稳再按 ↑ 或 ↓。',flush=True)
                if self.recovery:
                    # One hold only. Re-sample after capture so release during
                    # setup or reversal never sends the old direction.
                    if sign!=self.passive_sign or self.at_limit(sign):
                        return
                    if sign<0:
                        low = home.HOME[1,3]+min(self.y,self.ref)-.5
                        gap = passive_clearance(q,self.tcp[:3,:3],low)
                        if gap<=PRESET_RESERVE_MM:
                            self.stop()
                            print(f'已停发下降，模型净空 {gap:.2f} mm，失能时需大于 {PRESET_RESERVE_MM:g} mm。可以按 ↑ 抬离。',flush=True)
                            return
                if sign!=0 or not fb['combo_closed'] or self.gap>=.025:
                    steady = None
                if held or down:
                    if (ready and sign==0 and self.tag is None and fb['combo_closed']
                            and self.gap<.025 and held<=down):
                        if down=={home.LB}:
                            self.speed_index = next_speed(self.arm)
                        elif down=={fingers.PRESET_KEY}:
                            print('已在 C+，可用 ↑↓ 调高，等 X 就绪后再单击。',flush=True)
                        elif down=={fingers.KEYS[1]}:
                            if max(abs(self.y),abs(self.ref))<=2.:
                                raise walk.RequestHome
                            print('Y 只在标准高度 ±2 mm 内回位。请先按 ↑ 或 ↓ 调整高度。',flush=True)
                        elif down=={walk.X} and steady is not None and self.can_walk():
                            if now-steady>=.15 and notified:
                                self.one_exchange(poll,send,target)
                                last = time.monotonic()
                                ready,steady = False,None
                                continue
                            print('X 未执行，请等 X 就绪后重新单击。' if self.orange else
                                  'X 未执行，请调至 +2 mm 以下并等 X 就绪后重新单击。',flush=True)
                        elif walk.X in down:
                            print('本组已结束，请先抬离并回位。' if not self.can_walk()
                                  else '请等 X 就绪后重新单击。',flush=True)
                    elif walk.X in down:
                        print('X 未执行，请松开方向键并等待停稳。',flush=True)
                    sign = None
                if self.tag is not None and (sign!=moving or self.at_limit(moving)):
                    self.stop()
                    ready = False
                    print(f'调高停发，当前 {self.y:+.2f} mm。松开方向键，等腕部停稳。',flush=True)
                if self.tag is None:
                    if sign==0:
                        ready = fb['combo_closed'] and self.gap<.025
                        if ready and self.can_walk():
                            if steady is None:
                                steady = now
                                notified = False
                            elif now-steady>=.15 and not notified and (self.orange or self.y<=2.):
                                label = f'下一轮 {self.completed+1}/{walk.REPEAT_ROUNDS}'
                                print(f'X 就绪，{label}，当前高度 {self.y:+.2f} mm。确认后退路径和指腹位置后再单击。',flush=True)
                                notified = True
                    elif sign is None or not ready or self.at_limit(sign):
                        if ready and sign:
                            print('已到调高边界或方向不可用，请松开方向键。',flush=True)
                        ready = False
                    else:
                        require(fb['combo_closed'] and self.gap<.025,'调高起点未停稳')
                        pair.start_sample(np.array([fb['tcp_pose'],fb['reference_tcp_pose']]),fb,wrist_jog=True)
                        self.series = None  # A deliberate height change starts a new level.
                        self.tag = time.monotonic_ns()
                        moving,mark,progress,started = sign,self.y,now,now
                        speed,report,confirmed = .2,now-1.,False
                        ready = False
                else:
                    if fb['height_tag']==self.tag and not fb['combo_closed']:
                        confirmed = True
                    else:
                        require(not confirmed and now-started<.10,'调高请求未确认或接收端已停止')
                    travel = moving*(self.y-mark)
                    require(travel>-.05 and now-progress<.65,'腕部反向或未持续跟随')
                    if travel>=.025:
                        mark,progress = self.y,now
                    echo = np.max(abs(np.subtract(fb['controller_cmd_deg'],fb['reference_joint_deg'])))
                    tracking = confirmed and fb.get('position_bootstrap') is False and echo<.005
                    speed = min(SPEED_MM_S if tracking else 1.,speed+10*min(dt,.01))
                if self.tag is not None and self.manual:
                    speed = min(speed,SPEEDS[self.speed_index])
                if not self.recovery:
                    send(target)
                velocity = speed*moving if self.tag is not None else 0.
                if velocity:
                    self.publish(velocity)
                    if now-report>=.5:
                        print(f'相对平掌悬停 01 高度 {self.y:+.2f} mm，速度指令 {velocity:+.2f} mm/s',flush=True)
                        report = now
                if velocity or (self.rows and fb['host_ns']-self.last_motion_ns<300_000_000):
                    if velocity:
                        self.last_motion_ns = fb['host_ns']
                    self.rows.append(dict(feedback_snapshot(fb),height_mm=float(self.y),
                                          velocity_mm_s=velocity,hand_rad=q.tolist(),
                                          poll_ms=dt*1000,held_keys=sorted(held),pressed_keys=sorted(down),
                                          hat_x=self.pad.axes[ABS_HAT0X],hat_y=self.pad.axes[ABS_HAT0Y],
                                          hat_events=list(getattr(self.pad,'hat_events',()))))
        finally:
            self.pad.height_active = self.pad.height_speed_button = False
            self.stop()
