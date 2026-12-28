"""B-arm flange jog planner. SDK base mm, joint angles in degrees. No I/O."""
from dataclasses import dataclass
import numpy as np

# Right-arm base mount Rx(+90 deg) in body frame.
BASE_TO_BODY = np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
RIGHT_BASE = BASE_TO_BODY.T @ np.array([0.,-1.,0.])
DIRECTION = {'A': 1, 'B': -1}
STEP_MM = 10.


def array(value, shape):
    x = np.asarray(value, dtype=float)
    if x.shape != shape or not np.isfinite(x).all():
        raise ValueError(f'无效数据，预期形状 {shape}')
    return x


def pose(value):
    m = array(value, (4,4))
    r = m[:3,:3]
    if (not np.allclose(m[3], [0,0,0,1]) or np.linalg.det(r) < .999
            or not np.allclose(r.T@r, np.eye(3), atol=1e-5)):
        raise ValueError('法兰位姿无效')
    return m


def delta(key):
    if key not in DIRECTION:
        raise ValueError('动作键必须是 A 或 B')
    return DIRECTION[key]*STEP_MM*RIGHT_BASE


@dataclass(frozen=True)
class Line:
    key: str
    times: np.ndarray
    poses: np.ndarray
    speed: np.ndarray
    anchor: np.ndarray

    def progress(self, measured):
        d = pose(measured)[:3,3] - self.poses[0,:3,3]
        axis = delta(self.key)/STEP_MM
        return float(d@axis), float(np.linalg.norm(d-axis*(d@axis)))


def plan(start, key, anchor_mm, *, duration=3., hz=200):
    """Offline design timing only. Anchor must come from the receiver."""
    start = pose(start)
    anchor = array(anchor_mm, (3,)).copy()
    if not 2 <= duration <= 60 or hz not in (100,200):
        raise ValueError('无效规划时长或频率')
    times = np.linspace(0., duration, int(np.ceil(duration*hz))+1)
    u = times/duration
    s = u**3*(10+u*(-15+6*u))
    poses = np.repeat(start[None], len(times), axis=0)
    poses[:,:3,3] += s[:,None]*delta(key)
    if np.max(np.linalg.norm(poses[:,:3,3]-anchor, axis=1)) >= 21.:
        raise ValueError('轨迹超出 21 mm 包络')
    return Line(key, times, poses, STEP_MM*30*u**2*(1-u)**2/duration, anchor)


def solve_sdk04(line, tcp, measured_deg, bounds_deg, max_rate_deg_s):
    """Precompute with initialized Tcp04. Never send a partial trajectory."""
    bounds = array(bounds_deg, (7,2))
    rates = array(max_rate_deg_s, (7,))
    if np.any(rates <= 0):
        raise ValueError('关节限速无效')
    q = array(measured_deg,(7,)).copy()
    rows = []
    current = pose(tcp.kine.fk(q.tolist()))
    for i, target in enumerate(line.poses):
        if i:
            # Correct accumulated translation error against absolute waypoints.
            dx = target[:3,3]-current[:3,3]
            ok, result, _ = tcp.solve_tcp_delta_ik(q.tolist(), dx.tolist(), [0.]*3, 0)
            if not ok:
                raise ValueError(f'第 {i} 点逆解失败')
            next_q = array(result, (7,)).copy()
            dt = line.times[i]-line.times[i-1]
            if np.any(abs(next_q-q) > np.minimum(2., rates*dt)+1e-9):
                raise ValueError(f'第 {i} 点关节跳变或超速')
            q = next_q
            current = pose(tcp.kine.fk(q.tolist()))
        if np.any(q <= bounds[:,0]) or np.any(q >= bounds[:,1]):
            raise ValueError(f'第 {i} 点关节越界')
        if (np.linalg.norm(current[:3,3]-target[:3,3]) > .025
                or np.linalg.norm(current[:3,:3]-target[:3,:3]) > .001
                or np.linalg.norm(current[:3,3]-line.anchor) >= 21.):
            raise ValueError(f'第 {i} 点正解与规划不符或超出包络')
        rows.append(q)
    return np.stack(rows)


class Trigger:
    """One action per fresh press. Caller must stop streaming on cancel."""
    def __init__(self):
        self.ready = False
        self.active = None

    def update(self, rb, buttons, *, connected=True, finished=False, fault=False):
        keys = set(buttons)
        if not connected or not rb or fault or len(keys)>1 or not keys<=DIRECTION.keys():
            self.ready = False
            self.active = None
            return 'cancel'
        if self.active:
            if finished:
                self.active = None
                self.ready = False
            return None
        if not keys:
            self.ready = True
        elif self.ready:
            self.active = keys.pop()
            self.ready = False
            return self.active
        return None


class Cursor:
    """Feedback-gated dry-run cursor. One sample per tick, never catches up."""
    def __init__(self, line):
        self.line = line
        self.index = 0
        self.status = 'running'
        self.settled = 0
        self.waited = 0

    def tick(self, measured, *, rb, fresh, fault=False):
        if self.status != 'running':
            return None
        if not rb or not fresh or fault:
            self.status = 'cancelled'
            return None
        try:
            actual = pose(measured)
            progress, lateral = self.line.progress(actual)
        except ValueError:
            self.status = 'invalid'
            return None
        target = self.line.poses[self.index]
        error = np.linalg.norm(target[:3,3]-actual[:3,3])
        if (lateral >= .6 or error >= .65 or not -.25 < progress < STEP_MM+.25
                or np.linalg.norm(actual[:3,:3]-target[:3,:3]) >= .012
                or np.linalg.norm(actual[:3,3]-self.line.anchor) >= 21.):
            self.status = 'deviation'
            return None
        if self.index == len(self.line.times)-1:
            self.waited += 1
            self.settled = self.settled+1 if error < .25 else 0
            dt = self.line.times[1]
            if self.settled*dt >= .35:
                self.status = 'complete'
            elif self.waited*dt >= 6:
                self.status = 'timeout'
            return None
        self.index += 1
        return self.index


def linear_preview(line, feedback):
    """Local differential estimate only. Never feed these values to the SDK."""
    if feedback.get('jacobian_rows') != 'v_m_per_rad,w_rad_per_rad':
        raise ValueError('雅可比单位未知')
    jac = array(feedback['jacobian'], (6,7))
    twist = np.zeros(6)
    twist[:3] = delta(line.key)/1000
    change, _, rank, _ = np.linalg.lstsq(jac, twist, rcond=1e-6)
    if rank < 6 or np.linalg.norm(jac@change-twist) > 1e-8:
        raise ValueError('局部雅可比秩不足或残差过大')
    return np.rad2deg(change)
