"""One supervised B-arm return. No arbitrary joint or pose targets on the wire."""
import math

from .wrist_step import CM_LEAD, CM_TIMEOUT, PositionSegment

# Zero-height flat_hover_01. The sender checks the installed receiver against
# the capture before arming. ROS runs separately from the cooking package.
HOME_Q = (-42.831272125, -54.779651642, 15.614339828, -102.190910339,
          54.706291199, -3.276457787, 9.344352722)
HOME_XYZ = (408.144616362, -251.474908652, 64.128503772)
HOME_RADIUS = 80.
PREFIX = 'xbox:flat-hover-01:'
HOLD = (.01, 0., 0., 0., 0., 0.)  # heartbeat token, never integrated as velocity
STOP = (0.,)*6


def duration_ticks(q, xyz):
    if len(q) != 7 or not all(map(math.isfinite, q)):
        raise RuntimeError('回位起始角无效')
    distance = math.dist(xyz, HOME_XYZ)
    joint = max(abs(a-b) for a,b in zip(q, HOME_Q))
    if not (distance <= 75. and abs(xyz[1]-HOME_XYZ[1]) <= 8. and joint <= 12.):
        raise RuntimeError('超出平掌悬停 01 回位范围')
    # 200 Hz, half-second acceleration and deceleration. Additional hard
    # Cartesian and joint increment checks use the actual FK at every tick.
    return 100 + math.ceil(200*max(.5, distance/6., joint/1.))


def interpolate(start, tick, ticks):
    ramp = 100
    # A small nonzero start slope makes the first float32 command observable.
    def ease(t):
        return .05*t + .95*t*t/(2*ramp)
    total = ticks - 2*ramp + 2*ease(ramp)
    x = (ease(tick) if tick < ramp else total-ease(ticks-tick)
         if tick > ticks-ramp else ease(ramp)+tick-ramp)
    return [a + (b-a)*(x/total) for a,b in zip(start, HOME_Q)]


class PositionHome(PositionSegment):
    def __init__(self):
        super().__init__()
        self.prefix = PREFIX
        self.tick = self.ticks = 0
        self.done = False

    def accept(self, label, data, now_ns):
        if tuple(data) not in (HOLD, STOP):
            return False
        if self.tag and tuple(data) == HOLD and not label.startswith(f'{self.prefix}{self.tag}:'):
            return False
        return super().accept(label, data, now_ns)

    def fresh(self, now_ns):
        if self.closed or not 0 <= now_ns-self.stamp < CM_TIMEOUT*1e9:
            raise RuntimeError('回位按键已松开或输入超时')

    def candidate(self, q, measured, ref, actual, frame, now_ns):
        self.fresh(now_ns)
        if self.frame is not None and frame <= self.frame:
            raise RuntimeError('回位反馈帧未更新')
        self.frame = frame
        if not self.tick:
            self.start = list(q)
            self.ticks = duration_ticks(q, ref)
        if not (len(measured)==7 and all(abs(a-b) < .15 for a,b in zip(q,measured))
                and math.dist(ref,actual) < .70 and abs(actual[1]-HOME_XYZ[1]) < 9.):
            raise RuntimeError('回位实测跟踪或高度异常')
        if self.done:
            return None
        return interpolate(self.start, self.tick+1, self.ticks)

    def allowed(self, ref, actual, target, now_ns):
        self.fresh(now_ns)
        if not (math.dist(ref,target) <= .05 and math.dist(target,HOME_XYZ) <= 76.
                and abs(target[1]-HOME_XYZ[1]) <= 8.5):
            raise RuntimeError('回位路径或增量超限')
        return math.dist(target,actual) <= CM_LEAD

    def commit(self):
        self.tick += 1
        self.done = self.tick == self.ticks
