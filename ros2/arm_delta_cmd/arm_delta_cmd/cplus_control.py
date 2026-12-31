"""Exclusive routing for the persistent C+ controller, B arm only."""
from .position_home import PositionHome, HOME_Q, HOME_XYZ
from .wrist_step import CplusSegment, REPEAT_ROUNDS
from .cplus_height import HEIGHT, MANUAL_HEIGHT, HeightSegment, station, in_lane

SURFACE_Y = 'xbox:cplus-control:surface-y-v4:'
SURFACE_X = 'xbox:cplus-control:surface-x-v4:'
WALK = 'xbox:cplus-control:x:'
RETURN = 'xbox:cplus-control:y:'


def walk_segment():
    walk = CplusSegment(repeat=True)
    walk.prefix = WALK
    return walk


def route(active, label, data, now_ns, reference, home_tcp):
    """Switch only between closed segments. A previous press can never resume."""
    next_segment = active
    if active.closed:
        if label.startswith(HEIGHT) and any(data):
            if getattr(active,'halves',0):
                return None
            if not isinstance(active,HeightSegment):
                next_segment = HeightSegment()
        elif label.startswith(RETURN) and any(data):
            next_segment = PositionHome()
            next_segment.prefix = RETURN
        elif isinstance(active, (PositionHome,HeightSegment)) and label.startswith(WALK) and any(data):
            next_segment = walk_segment()
            next_segment.set_live_anchor(home_tcp)
        if next_segment is not active:
            # Retain monotonicity across mode changes without inheriting travel.
            tag = label.split(':')[-2]
            if not (tag.isascii() and tag.isdecimal() and len(tag)<=20 and int(tag)>active.stamp):
                return None
            next_segment.stamp = active.stamp
    if (isinstance(next_segment,CplusSegment) and not next_segment.halves and any(data)
            and not all(abs(a-b)<.05 for a,b in zip(reference,HOME_Q,strict=True))):
        return None
    return next_segment if next_segment.accept(label,data,now_ns) else None


class SurfaceWalk(CplusSegment):
    """Keep the same anchor and height across individually triggered exchanges."""
    manual = True

    def __init__(self, prior=0):
        super().__init__(repeat=True)
        self.prior = prior
        self.prefix = SURFACE_X
        self.locked_y = None

    def accept(self, label, data, now_ns):
        if not super().accept(label,data,now_ns):
            return False
        if self.halves and self.prior:
            self.halves += self.prior
            self.prior = 0
        return True

    def check_line(self, p):
        super().check_line(p)
        if not in_lane(p,self.horizontal) or abs(p[1]-self.locked_y) >= .25:
            raise RuntimeError('倒手期间高度或水平范围异常')

    def delta(self, ref, actual, frame, speed, now_ns):
        if self.locked_y is None:
            if not all(station(p,self.horizontal)==(self.halves-1)//2 for p in (ref,actual)):
                raise RuntimeError('手动倒手起点已经偏移')
            self.anchor = list(ref)
            self.locked_y = ref[1]
        return super().delta(ref,actual,frame,speed,now_ns)


class SurfaceReturn(PositionHome):
    manual = True

    def __init__(self):
        super().__init__()
        self.prefix = SURFACE_Y

    def candidate(self,q,measured,ref,actual,frame,now_ns):
        if not self.tick and any(abs(p[1]-HOME_XYZ[1])>2. for p in (ref,actual)):
            raise RuntimeError('请抬回标准高度 ±2 mm 内再回位')
        return super().candidate(q,measured,ref,actual,frame,now_ns)


def incomplete(active):
    # A second half can be interrupted with an even counter.
    return isinstance(active,SurfaceWalk) and active.closed and active.halves>0 and active.travel<2.40


def route_manual(active, label, data, now_ns, home_tcp):
    # Never switch a moving segment. Retain progress across height changes.
    if len(data)!=6:
        return None
    selected = active
    if active.closed and any(data):
        if label.startswith(SURFACE_Y):
            selected = SurfaceReturn()
        elif isinstance(active,(HeightSegment,SurfaceReturn)) and label.startswith(SURFACE_X):
            halves = getattr(active,'halves',0)
            if halves%2 or halves>=2*REPEAT_ROUNDS:
                return None
            selected = SurfaceWalk(halves)
        elif isinstance(active,(SurfaceWalk,SurfaceReturn)) and label.startswith(MANUAL_HEIGHT):
            selected = HeightSegment(manual=True)
            selected.halves = getattr(active,'halves',0)
            if incomplete(active):
                selected.halves |= 1
        if selected is not active:
            selected.set_live_anchor(home_tcp)
            tag = label.split(':')[-2]
            if not (tag.isascii() and tag.isdecimal() and len(tag)<=20 and int(tag)>active.stamp):
                return None
            selected.stamp = active.stamp
    if isinstance(selected,HeightSegment) and selected.halves%2 and data[1]<0:
        return None
    return selected if selected.accept(label,data,now_ns) else None


def feedback(active):
    running = isinstance(active,PositionHome) and not active.closed
    manual = getattr(active,"manual",False)
    return dict(surface_interrupted=incomplete(active), height_v1=not manual, height70_v4=manual, height_tag=active.tag if isinstance(active,HeightSegment) else 0,
                home_q_deg=HOME_Q, home_tick=active.tick if running else 0,
                home_tag=active.tag if running else 0, home_done=running and active.done,
                home_closed=not running, combo_closed=active.closed)
