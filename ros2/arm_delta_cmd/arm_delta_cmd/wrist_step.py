"""Pure finite wrist references shared by the ROS receiver and offline simulation."""
import math

WALK_SECONDS = 2.35

# Project startup checks in degrees. Only the horizontal B-arm jog may
# accept the wider static J1 offset; motion tracking has separate limits.
PAIR_START_DEG = (.15, .20, .15, .15, .15, .15, .15)
WRIST_JOG_START_DEG = (.50, *PAIR_START_DEG[1:])

# Separate wire label so a legacy Xbox publisher cannot drive position mode.
POSITION_LABEL = 'xbox:position3'
POSITION_FAST_LABEL = 'xbox:position3:fast'
POSITION_FAST_SPEED = 1.6  # mm/s
POSITION_START_MM = .25
POSITION_START_DEG = .05


# Inferred from this SDK04 setup's recorded RT serials and host times.
# A 1 kHz counter rolls over near 1,000,000. The SDK adapter rejects zero.
RT_PERIOD = 1_000_000


def rt_advanced(previous, current, elapsed_ms, *, max_gap_ms=60.):
    """Accept a crossing only when both counter endpoints and the clock agree."""
    if type(current) is not int or current <= 0:
        return False
    if previous is None:
        return True
    if current > previous:
        # A delayed packet from before rollover is numerically much larger.
        return not (previous <= 1000 and current >= RT_PERIOD-1000
                    and elapsed_ms is not None and elapsed_ms <= 1000)
    if (current == previous or elapsed_ms is None or not 0 < elapsed_ms <= max_gap_ms
            or not RT_PERIOD-max_gap_ms <= previous <= RT_PERIOD
            or current > max_gap_ms):
        return False
    return abs((RT_PERIOD-previous+current)-elapsed_ms) <= 3.


def verify_position_ratios(tool):
    for key in ('vel_ratio', 'acc_ratio'):
        value = tool.get(key)
        if type(value) not in (int, float) or not 1 <= value <= 10:
            raise RuntimeError(f'位置点动要求 {key} 在 1%～10%，回读 {value}，请核对上位机')


def verify_position_start(actual, reference, q, target):
    if actual is None or reference is None or q is None or target is None:
        raise RuntimeError('位置模式缺少有效的起步目标或实测位姿')
    gap = math.dist([r[3] for r in actual[:3]], [r[3] for r in reference[:3]])
    if not gap < POSITION_START_MM:
        raise RuntimeError(f'位置模式起步目标差 {gap:.3f} mm，请在上位机核对目标与实测')
    if len(q) != 7 or len(target) != 7 or not all(abs(a-b) < POSITION_START_DEG for a,b in zip(q,target)):
        raise RuntimeError(f'位置模式起步关节偏差需小于 {POSITION_START_DEG}°')


class PositionStart:
    """Use ARM_OUT while idle. ARM_IN can still echo a previous mode's final input."""
    def __init__(self, fk):
        self.fk = fk
        self.initial = self.sent = None
        self.confirmed = False

    def observe(self, fb, now):
        state = fb['controller_state']
        if (state['cur'], state['cmd'], state['err']) != (1, 1, 0):
            raise RuntimeError('位置跟随状态变化')
        raw, servo, q = (fb.get(k) for k in ('controller_cmd_deg', 'servo_cmd_deg', 'q_deg'))
        if any(x is None or len(x) != 7 or not all(map(math.isfinite, x)) for x in (raw, servo, q)):
            raise RuntimeError('位置模式缺少有效的输入、输出或实测角')
        actual, active = self.fk(q), self.fk(servo)
        verify_position_start(actual, active, q, servo)
        if self.sent is not None:
            target, frame, deadline = self.sent
            if now >= deadline:
                raise RuntimeError('位置模式首点未及时回读，停止发送')
            if math.dist(self.origin, [row[3] for row in actual[:3]]) >= .1:
                raise RuntimeError('首点回读期间右臂偏移过大')
            if (rt_advanced(frame, fb['rt_frame'], (now-self.frame_time)*1000, max_gap_ms=100.)
                    and list(raw) != self.initial
                    and max(abs(a-b) for a,b in zip(raw,target)) < .00001):
                self.confirmed = True
                return True
            if list(raw) != self.initial:
                raise RuntimeError('位置模式首点回读不符')
            return False

        if self.initial is None:
            self.initial, self.anchor = list(raw), list(servo)
            self.origin = [row[3] for row in actual[:3]]
        if list(raw) != self.initial or any(abs(a-b) >= limit for a,b,limit in zip(raw,q,PAIR_START_DEG)):
            raise RuntimeError('起步前输入回读变化或关节偏差过大')
        if (max(abs(a-b) for a,b in zip(servo,self.anchor)) >= .005 or
                math.dist(self.origin, [row[3] for row in actual[:3]]) >= .1):
            raise RuntimeError('位置模式起步前右臂未保持静止')
        self.frame, self.frame_time = fb['rt_frame'], now
        return True

    def first_target(self, target, now):
        # First regular IK increment only. Never push a target just to synchronize.
        if (self.sent is not None or len(target) != 7 or
                not all(abs(a-b) < .005 for a,b in zip(target,self.anchor))):
            raise RuntimeError('位置模式首个增量异常')
        self.sent = (list(target), self.frame, now + .1)


class ZStep:
    """One finite reference displacement per press, independent of heartbeat count."""
    def __init__(self):
        self.tag = self.done = None
        self.left = 0
        self.last_id = 0

    def accept(self, label, data, hz, running):
        walk = label.startswith('xbox:walk:')
        if not walk and not label.startswith('xbox:z5:'):
            return False
        suffix = label.split(':',2)[2]
        if walk:
            if list(data) != [0,0,2.5,0,0,0]:
                return False
        elif list(data) not in ([0,0,5,0,0,0],[0,0,-5,0,0,0]):
            return False
        if not suffix.isdecimal() or len(suffix)>20:
            return False
        if self.tag == label:
            return running and self.left>0 and self.mm == data[2]
        if running or int(suffix)<=self.last_id:
            return False
        self.last_id = int(suffix)
        self.tag = label
        self.origin = None
        self.mm = float(data[2])
        self.walk = walk
        self.left = self.count = max(1,round(hz*(WALK_SECONDS if walk else 1)))
        return True

    def advance(self):
        self.left -= 1
        return self.mm*(self.count-self.left)/self.count

    def translation(self):
        z = self.advance()
        if not self.walk:
            return [0.,0.,z]
        u = z/2.5
        def ease(x):
            x = min(1.,max(0.,x))
            return x**3*(10+x*(-15+6*x))
        return [0.,1.625*(ease(u/.3)-ease((u-.7)/.3)),2.5*ease((u-.3)/.4)]

    def cancel(self):
        self.left = 0
        self.tag = None


CM_SPEED = 10.  # mm/s
CM_TIMEOUT = .06
CM_LABEL = 'xbox:position3:10:'
LIVE_LABEL = 'xbox:position-live:'
# All three distances are in mm from the same receiver startup TCP.
LIVE_RADIUS = 50.
LIVE_GUARD = LIVE_RADIUS + 1.
LIVE_ENVELOPE = LIVE_GUARD + 1.
CM_LEAD = .63  # mm, no extra allowance


class PositionSegment:
    """One horizontal segment per trigger, paced by fresh local heartbeats."""
    def __init__(self, *, live=False):
        self.live = live
        self.prefix = LIVE_LABEL if live else CM_LABEL
        self.anchor = None
        self.horizontal = None
        self.tag = self.stamp = 0
        self.closed = True

    def set_live_anchor(self, tcp):
        # The hand's forward direction is flange +Z projected onto base XZ.
        x, z = tcp[0][2], tcp[2][2]
        length = math.hypot(x, z)
        if not math.isfinite(length) or length < .1:
            raise RuntimeError('不能确定连续移动的水平前向')
        self.horizontal = (x/length, z/length)
        self.anchor = [tcp[i][3] for i in range(3)]

    def accept(self, label, data, now_ns):
        # Both endpoints are on localhost. Reject queued, duplicate and expired inputs.
        parts = label.removeprefix(self.prefix).split(':')
        if (not label.startswith(self.prefix) or len(parts) != 2
                or not all(x.isascii() and x.isdecimal() and len(x) <= 20 for x in parts)):
            return False
        tag, stamp = map(int, parts)
        if not (0 < tag <= stamp and self.stamp < stamp <= now_ns and now_ns-stamp < 30_000_000):
            return False
        speed = math.hypot(data[0], data[2])*10.
        if not speed:
            self.closed = True
            self.stamp = stamp
            return True
        axis = [v*10./speed for v in data[:3]]
        if tag > self.tag:
            if not self.closed or speed > 1.000001 or stamp-tag > 100_000_000:
                return False
            self.tag, self.axis, self.closed = tag, axis, False
            self.origin = self.frame = None
            self.travel = 0.
        elif (tag != self.tag or self.closed or math.dist(axis, self.axis) > 1e-6
              or stamp-self.stamp >= CM_TIMEOUT*1e9):
            return False
        self.stamp = stamp
        return True

    def check_frame(self, frame, now_ns, message):
        elapsed_ms = (now_ns-self.frame_ns)/1e6 if self.frame is not None else None
        if not rt_advanced(self.frame,frame,elapsed_ms):
            raise RuntimeError(f'{message}，帧 {self.frame} → {frame}，间隔 {elapsed_ms} ms')
        self.frame, self.frame_ns = frame, now_ns

    def delta(self, ref, actual, frame, speed, now_ns):
        if self.closed or now_ns-self.stamp >= CM_TIMEOUT*1e9:
            raise RuntimeError('10 mm/s 档输入已过期，取消剩余行程')
        self.check_frame(frame, now_ns, '10 mm/s 档运动反馈未更新')
        if self.origin is None:
            self.origin = ref
            self.start = actual
        progress = sum((x-y)*a for x,y,a in zip(ref, self.origin, self.axis))
        if abs(actual[1]-self.start[1]) >= .6 or math.dist(ref, actual) >= .65:
            raise RuntimeError('位置单步高度或跟踪偏差超限')
        # Bound the requested path even if the sender disappears at top speed.
        if self.live:
            if (self.anchor is None or abs(actual[1]-self.anchor[1]) >= .6
                    or not math.dist(actual, self.anchor) < LIVE_GUARD):
                raise RuntimeError('连续移动超出启动位置范围')
            step = min(speed/200., CM_SPEED/200.)
        else:
            step = min(speed/200., CM_SPEED/200., 3.-self.travel, 3.-progress)
        if step <= 1e-8:
            return None
        return [step*a for a in self.axis]

    def allowed(self, ref, actual, target, now_ns):
        if now_ns-self.stamp >= CM_TIMEOUT*1e9:
            raise RuntimeError('发送前输入已过期')
        if self.live:
            if (self.anchor is None or self.horizontal is None
                    or not math.dist(target, self.anchor) < LIVE_GUARD
                    or abs(target[1]-self.anchor[1]) >= .6):
                raise RuntimeError('连续移动目标超出启动位置范围')
            x, z = self.horizontal
            lateral = (target[0]-self.anchor[0])*z - (target[2]-self.anchor[2])*x
            if not abs(lateral) < .6:
                raise RuntimeError('连续移动参考偏离启动时的水平直线')
        if (math.dist(target, ref) > .051 or (not self.live and math.dist(target, self.origin) > 3.01)
                or abs(target[1]-self.origin[1]) >= .6):
            raise RuntimeError('位置单步逆解偏离计划')
        # Skip this tick if the arm needs to catch up. Never add skipped distance later.
        return math.dist(target, actual) <= CM_LEAD


ONCE_LABEL = 'xbox:cplus-once:'
REPEAT_LABEL = 'xbox:cplus-repeat-50:'
HALF_MM = 2.5
REPEAT_ROUNDS = 10
REPEAT_MM = REPEAT_ROUNDS * 2 * HALF_MM
if REPEAT_MM > LIVE_RADIUS:
    raise ValueError('联动累计行程超过水平移动范围')


class CplusSegment(PositionSegment):
    """Bound travel across separate presses independently of the sender."""
    def __init__(self, *, repeat=False):
        super().__init__()
        self.rounds = REPEAT_ROUNDS if repeat else 1
        self.prefix = REPEAT_LABEL if repeat else ONCE_LABEL
        self.halves = 0

    def accept(self, label, data, now_ns):
        speed = math.hypot(data[0],data[2])*10.
        if speed:
            if self.horizontal is None or not speed <= 7.5:
                return False
            x,z = self.horizontal
            if math.dist([data[0]*10./speed,data[2]*10./speed],[-x,-z]) > .006:
                return False
            if self.closed and (self.halves >= 2*self.rounds or (self.halves and self.travel < 2.40)):
                return False
        previous = self.tag
        accepted = super().accept(label,data,now_ns)
        if accepted and self.tag != previous:
            self.halves += 1
        return accepted

    def check_line(self, p):
        x,z = self.horizontal
        dx,dy,dz = [a-b for a,b in zip(p,self.anchor)]
        if not (-.15 < -dx*x-dz*z < 5*self.rounds+.15 and math.hypot(dy,dx*z-dz*x) < .6):
            raise RuntimeError(f'联动越出启动后方 {5*self.rounds} mm 路径')

    def delta(self, ref, actual, frame, speed, now_ns):
        self.check_line(actual)
        self.check_line(ref)
        change = super().delta(ref,actual,frame,speed,now_ns)
        if change is None:
            return None
        progress = sum((a-b)*v for a,b,v in zip(ref,self.origin,self.axis))
        step = min(math.hypot(*change),HALF_MM-self.travel,HALF_MM-progress)
        return [step*a for a in self.axis] if step>1e-8 else None

    def allowed(self, ref, actual, target, now_ns):
        self.check_line(target)
        if not math.dist(target,self.origin) <= HALF_MM+.01:
            raise RuntimeError('单轮联动半步超程')
        return super().allowed(ref,actual,target,now_ns)
