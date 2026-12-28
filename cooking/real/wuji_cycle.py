"""Two half-steps in free space. Distances in mm, angles in radians."""
from xml.etree import ElementTree
import numpy as np
from cooking.real import wuji_jog as jog

TIP_LIFT_MM = 8.0
DIP_MM = 2.0
DIP_SECONDS = .45  # one way, wrist stationary
DIP_POINTS = 15


def ease(u):
    u = min(1.,max(0.,u))
    return u**3*(10+u*(-15+6*u))


def profile(u):
    # 0.9 s lift, 1.2 s traverse at clearance, 0.9 s lower.
    return ease((u-.3)/.4), ease(u/.3)-ease((u-.7)/.3)


def paths(q, rotation, thumb=False):
    result = {}
    for key,group in jog.GROUP.items():
        for height in (TIP_LIFT_MM, 5.3125, 4., 3.5, 3.):
            try:
                result[key] = _half_path(q, rotation, thumb, height, key, group)
            except ValueError as exc:
                last_error = str(exc)
                print(f'{height:.2f} mm 未通过，{exc}',flush=True)
                continue
            print(f'{jog.LABEL[key]} 抬指目标 {height:.2f} mm',flush=True)
            break
        else:
            raise ValueError(f'{jog.LABEL[key]} 各档均未通过，{last_error}') from None
    if not np.allclose(result[jog.INDEX][-1],result[jog.PAIR][0]):
        raise ValueError('两段交接不连续')
    return result


def _half_path(q, rotation, thumb, height, key, group):
    from cooking.real.wuji_right import MODEL, Model
    q = np.asarray(q).reshape(20)
    m = Model()
    # Simulation mount Rx(pi), SDK +Z right, +Y up.
    palm = np.asarray(rotation) @ np.diag([1.,-1.,-1.])
    path = np.tile(q,(101+2*DIP_POINTS,1))
    for k in range(101+DIP_POINTS):
        u = min(1., k/100)
        dip = DIP_MM*ease((k-100)/DIP_POINTS)
        progress,lift = profile(u)
        if thumb:
            path[k,2:4] += lift*np.array([-.035,.05])
        for i in (1,2,3):
            sl = slice(4*i,4*i+4)
            phase = progress if key == jog.INDEX else 1.-progress
            dz = (2.5 if i == 1 else -2.5)*phase
            dy = -1.625*lift
            if i in group:
                dy += height*lift - dip
            delta = palm.T @ [0.,dy,dz]
            length = np.linalg.norm(delta)
            if length:
                m.toward_wrist = delta/length
                try:
                    path[k,sl] = m.step(i,q[sl],length)
                except ValueError as exc:
                    name = ('食指','中指','无名指')[i-1]
                    raise ValueError(f'{jog.LABEL[key]} 第{k}点，{name}目标不可达，起始 S3 {np.degrees(q[4*i+2]):.1f}°') from exc
    # Retrace the dip exactly so no vertical offset accumulates.
    path[101+DIP_POINTS:] = path[100:100+DIP_POINTS][::-1]
    for i in (1,2,3):
        for j,(_,_,spec) in enumerate(m.chain[i][:4]):
            check(path[:,4*i+j],spec[1],spec[2])
    if thumb:
        root = ElementTree.parse(MODEL)
        for i,name in enumerate(('cmc_flex','cmc_abd','mcp','ip')):
            lim = root.find(f"joint[@name='r_thumb_{name}']/limit")
            check(path[:,i],float(lim.get('lower')),float(lim.get('upper')))
    errors = []
    for label, values, limit in [('起点增量',abs(path-q),np.deg2rad(8)),
                                 ('相邻点变化',abs(np.diff(path,axis=0)),.01)]:
        k,j = np.unravel_index(values.argmax(),values.shape)
        if not values[k,j] < limit:
            name = ('拇指','食指','中指','无名指','小指')[j//4]
            stage = '抬起' if k<=30 else '横移' if k<=70 else '落下' if k<=100 else '下探/回位'
            errors.append(f'{stage}第{k}点 {name} S{j%4+1} {label} {np.degrees(values[k,j]):.2f}°'
                          f'（限值 {np.degrees(limit):.2f}°），该指起始 S3 {np.degrees(q[j//4*4+2]):.1f}°')
    if errors:
        raise ValueError(jog.LABEL[key]+' 规划失败，'+'，'.join(errors)+'')
    return path


def check(values, low, high):
    if not np.all((values > low+.03) & (values < high-.03)):
        raise ValueError('循环轨迹接近关节限位')


def interpolate(target, path, phase):
    f = np.clip(phase*100,0.,len(path)-1)
    i = min(len(path)-2,int(f))
    goal = path[i]+(f-i)*(path[i+1]-path[i])
    target[:] += np.clip(goal-target,-.0015,.0015)
    return f >= len(path)-1 and np.max(abs(target-path[-1])) < 1e-6


def wrist_envelope(fb):
    # Each segment is straight, so its maximum radius occurs at an endpoint.
    corners = np.array([[0,0,0],[0,1.625,0],[0,1.625,2.5],[0,0,2.5]])
    try:
        anchor = np.asarray(fb['envelope_anchor_mm'],float)
        radius = float(fb['envelope_radius_mm'])
        poses = np.asarray([fb['reference_tcp_pose'],fb['tcp_pose']],float)
    except (KeyError,ValueError,TypeError):
        return '缺少腕部包络反馈，请核对接收端版本'
    if (anchor.shape != (3,) or poses.shape != (2,4,4) or
            not np.isfinite(anchor).all() or not np.isfinite(poses).all()
            or not np.isfinite(radius) or radius <= 0):
        return '腕部包络或位姿反馈无效'
    peak = np.linalg.norm(poses[:,None,:3,3]-anchor+corners,axis=-1).max()
    if peak > radius:
        return f'预计腕部距锚点最大 {peak:.4f} mm，超出 {radius:g} mm 包络'


class Walk:
    def __init__(self, execute, rotation):
        self.execute = execute
        self.rotation = rotation
        self.expected = jog.INDEX
        self.tag = self.key = None
        self.phase = 0.
        self.settled = False
        self.edges = jog.Edges()

    def finger_phase(self, now):
        # The hand worker samples the short dip at its own rate.
        landed = self.landed
        if landed is None:
            return self.phase
        return 1. + min(2.,max(0.,now-landed)/DIP_SECONDS)*DIP_POINTS/100

    def tick(self, held, down, now, feedback):
        zero = np.zeros(6)
        key = self.edges.read(held,down,self.key is not None)
        if key and key != self.expected:
            print('下一步请按',jog.LABEL[self.expected],flush=True)
        elif key:
            if self.execute:
                reason = wrist_envelope(feedback)
                if reason:
                    print(jog.LABEL[key], '未启动，'+reason, flush=True)
                    return '倒手未启动', zero
                r = np.asarray(feedback['tcp_pose'])[:3,:3]
                if not np.allclose(r,self.rotation,atol=.01):
                    raise RuntimeError('腕姿已改变，请松开 RB 重新规划')
            self.landed = None
            self.started = now
            self.phase = 0.
            self.settled = False
            self.tag = 'xbox:walk:'+str(int(now*1e9))
            self.key = key
            print(jog.LABEL[key], '换位开始，腕右移 2.5 mm',flush=True)
        if not self.key:
            return None
        age = now-self.started
        if age > 5:
            raise RuntimeError('倒手未完成，停止')
        if self.landed is not None:
            if not self.execute:
                self.settled = age >= 3.3 + 2*DIP_SECONDS
        elif not self.execute:
            self.phase = min(1.,age/3.)
            self.settled = age >= 3.3 + 2*DIP_SECONDS
        elif feedback.get('z_step_done') == self.tag:
            self.phase = 1.
        elif feedback.get('walk_tag') == self.tag and feedback.get('walk_phase') is not None:
            self.phase = max(self.phase,float(feedback['walk_phase']))
        if self.phase < 1.:
            stage = '抬起' if self.phase < .3 else ('横移' if self.phase < .7 else '落下')
            return '倒手 '+jog.LABEL[self.key]+' '+stage,np.array([0.,0.,.0025,0.,0.,0.])
        if self.landed is None:
            self.landed = now if self.execute else self.started+3.
        elapsed = now-self.landed
        self.phase = self.finger_phase(now)
        if elapsed < 2*DIP_SECONDS:
            return ('指尖下探 2 mm' if elapsed < DIP_SECONDS else '指尖回位'),zero
        if self.settled:
            self.expected = jog.PAIR if self.key == jog.INDEX else jog.INDEX
            self.key = self.tag = None
            print('下一步',jog.LABEL[self.expected],flush=True)
        return '倒手收尾',zero


def check_live():
    from cooking.real.resources import require_hardware
    require_hardware()
    from cooking.real import wuji_pair as p
    import rclpy as ros
    from contextlib import ExitStack
    with ExitStack() as stack:
        ros.init()
        stack.callback(ros.shutdown)
        node = ros.create_node('walk_readonly')
        stack.callback(node.destroy_node)
        arm = p.Arm(node,ros)
        arm.sample(4)
        h,s,d = p.open_right_hand(stack)
        q = p.hand.position(s)
        r = arm.sample(1)[0,:3,:3]
        for i,name in enumerate(('食指','中指','无名指'),1):
            print(name,'S1 至 S4（度）',np.degrees(q[4*i:4*i+4]).round(2))
        reason = wrist_envelope(arm.data)
        print('下一次倒手腕部预检', reason or '包络通过')
        paths(q,r)
        if reason:
            raise SystemExit(1)
        print('X/Y 三指轨迹规划通过，仅检查手指运动学，未使能、未发送动作。')


if __name__ == '__main__':
    try:
        check_live()
    except (ValueError,RuntimeError) as exc:
        raise SystemExit(str(exc)) from None
