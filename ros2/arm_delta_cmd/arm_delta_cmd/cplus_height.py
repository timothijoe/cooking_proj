"""Vertical-only receiver segment for supervised C+ free-space adjustment."""
import math

from .position_home import HOME_XYZ
from .wrist_step import CM_TIMEOUT, PositionSegment, REPEAT_MM

HEIGHT = 'xbox:cplus-control:height:'
MANUAL_HEIGHT = HEIGHT+'manual70-v4:'
LIMIT_MM = 30.
DOWN_MM = 70.
# The separate Y, longitudinal and lateral limits remain authoritative.
MANUAL_ENVELOPE = math.hypot(DOWN_MM,REPEAT_MM)+2.
RAISE_TO_MM = -1.
SPEED_MM_S = 2.
LEAD_MM = .25


def in_lane(p, horizontal):
    if horizontal is None:
        return inside(p,True)
    dx,dy,dz = [a-b for a,b in zip(p,HOME_XYZ)]
    x,z = horizontal
    return (-DOWN_MM <= dy <= LIMIT_MM and -.5 < -dx*x-dz*z < REPEAT_MM+.5
            and abs(dx*z-dz*x)<.5)


def station(p, horizontal):
    """Completed 5 mm positions relative to HOME. Never round a partial stroke up."""
    if not in_lane(p,horizontal) or horizontal is None:
        return None
    retreat = (HOME_XYZ[0]-p[0])*horizontal[0]+(HOME_XYZ[2]-p[2])*horizontal[1]
    count = round(retreat/5.)
    return count if abs(retreat-count*5.)<.45 else None


def inside(p, manual=False):
    return (math.hypot(p[0]-HOME_XYZ[0],p[2]-HOME_XYZ[2]) < .5
            and -(DOWN_MM if manual else LIMIT_MM) <= p[1]-HOME_XYZ[1] <= LIMIT_MM)


class HeightSegment(PositionSegment):
    def __init__(self, manual=False):
        super().__init__()
        self.manual = manual
        self.halves = 0
        self.prefix = MANUAL_HEIGHT if manual else HEIGHT

    def accept(self, label, data, now_ns):
        if (len(data)!=6 or any(data[i] for i in (0,2,3,4,5))
                or not abs(data[1])*10. <= SPEED_MM_S):
            return False
        # Share timestamp, sign, first-speed and deadman checks with the horizontal
        # segment. The wire and IK vectors are always in SDK base Y.
        return super().accept(label, [data[1],0.,0.,0.,0.,0.], now_ns)

    def contains(self, p):
        if self.manual:
            return in_lane(p,self.horizontal)
        return inside(p)

    def check(self, ref, actual, now_ns):
        if self.closed or not 0 <= now_ns-self.stamp < CM_TIMEOUT*1e9:
            raise RuntimeError('上下平移指令过期')
        if not (self.contains(ref) and self.contains(actual) and math.dist(ref,actual) < LEAD_MM):
            raise RuntimeError('上下平移越界或跟踪异常')

    def delta(self, ref, actual, frame, speed, now_ns):
        self.check(ref,actual,now_ns)
        if self.frame is not None and frame <= self.frame:
            raise RuntimeError('上下平移反馈未更新')
        self.frame = frame
        if not 0 < speed <= SPEED_MM_S:
            raise RuntimeError('上下平移速度异常')
        if self.origin is None:
            self.origin = list(ref)
        if any(math.hypot(p[0]-self.origin[0],p[2]-self.origin[2])>=.5 for p in (ref,actual)):
            raise RuntimeError('垂直调高期间水平漂移过大')
        direction = self.axis[0]
        limit = DOWN_MM if self.manual and direction < 0 else LIMIT_MM
        y = ref[1]-HOME_XYZ[1]
        room = limit-.05-direction*y
        if room <= 1e-6:
            return None
        return [0., direction*min(speed/200.,room), 0.]

    def allowed(self, ref, actual, target, now_ns):
        self.check(ref,actual,now_ns)
        if not (self.contains(target) and math.dist(ref,target) <= SPEED_MM_S/200.+.001
                and self.axis[0]*(target[1]-ref[1]) > 0
                and math.hypot(target[0]-ref[0],target[2]-ref[2]) < .001):
            raise RuntimeError('上下平移逆解越界')
        return math.dist(target,actual) < LEAD_MM
