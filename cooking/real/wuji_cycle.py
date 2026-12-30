"""Two half-steps in free space. Distances in mm, angles in radians."""
from xml.etree import ElementTree
import numpy as np
from cooking.real import wuji_jog as jog

from cooking.real.wuji_mount import FLANGE_FROM_HAND, MOUNT_LABEL, palm_rotation

TIP_LIFT_MM = 8.0
DIP_MM = 2.0
WALK_SECONDS = 2.35
DIP_SECONDS = .30  # one way, wrist stationary
DIP_POINTS = 15


class StepStats:
    """Compare the measured joints with the preceding command, in radians."""
    def __init__(self, key, started):
        self.key, self.started = key, started
        self.count = self.squares = self.peak = 0
        self.worst = 0

    def sample(self, delta, offset):
        self.count += delta.size
        self.squares += float(delta @ delta)
        i = int(np.argmax(abs(delta)))
        if abs(delta[i]) >= self.peak:
            self.peak, self.worst = abs(delta[i]), offset+i

    def report(self, now, result):
        finger = ('拇指','食指','中指','无名指')[self.worst//4]
        rms = np.degrees((self.squares/self.count)**.5)
        print(f'{jog.LABEL[self.key]} {result} 耗时 {now-self.started:.3f} s，'
              f'跟踪误差 RMS {rms:.3f}°，峰值 {np.degrees(self.peak):.3f}° '
              f'{finger} S{self.worst%4+1}', flush=True)


def ease(u):
    u = min(1.,max(0.,u))
    return u**3*(10+u*(-15+6*u))


def profile(u):
    # 0.705 s lift, 0.94 s traverse at clearance, 0.705 s lower.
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
    palm = palm_rotation(rotation)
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
        self.pending = None
        self.stats = None
        self.stage = '待命'

    def finger_phase(self, now):
        # The hand worker samples the short dip at its own rate.
        landed = self.landed
        if landed is None:
            return self.phase
        return 1. + min(2.,max(0.,now-landed)/DIP_SECONDS)*DIP_POINTS/100

    def tick(self, held, down, now, feedback):
        zero = np.zeros(6)
        # A late press is valid only while still held. Never replay a tap.
        if self.pending and (held != {self.pending} or down or now > self.deadline):
            self.pending = None
        key = self.edges.read(held,down,self.key is not None)
        if self.key is not None:
            other = jog.PAIR if self.key == jog.INDEX else jog.INDEX
            if (down == held == {other} and self.landed is not None
                    and now-self.landed >= 2*DIP_SECONDS):
                self.pending = other
                self.deadline = now + .4
                print('收尾期间按住下一键，松开取消', jog.LABEL[other], flush=True)
        elif self.pending:
            key, self.pending = self.pending, None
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
            self.stats = None
            self.key = key
            print(jog.LABEL[key], '换位开始，腕右移 2.5 mm',flush=True)
        if not self.key:
            return None
        age = now-self.started
        if age > 5:
            raise RuntimeError('倒手未完成，停止')
        if self.landed is not None:
            if not self.execute:
                self.settled = age >= WALK_SECONDS + .3 + 2*DIP_SECONDS
        elif not self.execute:
            self.phase = min(1.,age/WALK_SECONDS)
            self.settled = age >= WALK_SECONDS + .3 + 2*DIP_SECONDS
        elif feedback.get('z_step_done') == self.tag:
            self.phase = 1.
        elif feedback.get('walk_tag') == self.tag and feedback.get('walk_phase') is not None:
            self.phase = max(self.phase,float(feedback['walk_phase']))
        if self.phase < 1.:
            stage = '抬起' if self.phase < .3 else ('横移' if self.phase < .7 else '落下')
            return '倒手 '+jog.LABEL[self.key]+' '+stage,np.array([0.,0.,.0025,0.,0.,0.])
        if self.landed is None:
            self.landed = now if self.execute else self.started+WALK_SECONDS
        elapsed = now-self.landed
        self.phase = self.finger_phase(now)
        if elapsed < 2*DIP_SECONDS:
            return ('指尖下探 2 mm' if elapsed < DIP_SECONDS else '指尖回位'),zero
        if self.settled:
            self.expected = jog.PAIR if self.key == jog.INDEX else jog.INDEX
            self.key = self.tag = None
            self.edges.ready = not (held or down)
            print('下一步',jog.LABEL[self.expected],flush=True)
        return '倒手收尾',zero


def report_original_excursion(q, segments):
    # Include the measured start, not just the proposed preparation pose.
    origin = np.asarray(q).reshape(20)
    peak = np.degrees(np.max(abs(np.vstack(segments) - origin), axis=0))
    print(f'相对实测起点，候选轨迹中指 S3 最大变化 {peak[10]:.2f}°，无名指 S3 最大变化 {peak[14]:.2f}°。')
    if peak.max() >= 8:
        print('候选轨迹相对实测起点超出 8°，不可直接串联执行。')


def preview_ring(q, r):
    """Only for read-only diagnostics. Never return a motion path."""
    from contextlib import redirect_stdout
    from io import StringIO
    sample = np.asarray(q, dtype=float).reshape(20).copy()
    for degrees in (17, 20, 25, 30):
        if degrees <= np.degrees(sample[14]):
            continue
        sample[14] = np.radians(degrees)
        try:
            with redirect_stdout(StringIO()) as report:
                fallback = paths(sample, r)
        except ValueError:
            continue
        # Check the full requested lift directly, without height fallback.
        # Candidate angles are never substituted into the execution path.
        for middle, ring in ((np.degrees(sample[10]), degrees), (28, 20), (30, 22), (32, 24)):
            trial = sample.copy()
            trial[[10, 14]] = np.radians([middle, ring])
            if np.max(abs(trial - np.asarray(q).reshape(20))) >= np.deg2rad(8):
                continue
            try:
                x, y = [_half_path(trial, r, False, TIP_LIFT_MM, key, jog.GROUP[key])
                        for key in (jog.INDEX, jog.PAIR)]
            except ValueError:
                continue
            if not np.allclose(x[-1], y[0]):
                continue
            print(f'仅离线假设中指 S3 为 {middle:.2f}°，无名指 S3 为 {ring}°，其余关节不变，未发送动作，当前实测仍未通过。')
            report_original_excursion(q, (x, y))
            for key in (jog.INDEX, jog.PAIR):
                print(f'假设手型 {jog.LABEL[key]} 抬指目标 {TIP_LIFT_MM:.2f} mm')
            return
        print(f'仅离线假设无名指 S3 为 {degrees}°，其余关节不变，未发送动作，当前实测仍未通过。')
        report_original_excursion(q, tuple(fallback.values()))
        for line in report.getvalue().splitlines():
            if '抬指目标' in line:
                print('假设手型', line)
        return
    print('仅改变无名指 S3 的候选手型均未通过。')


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
        q = np.array(p.hand.position(s), copy=True)
        r = arm.sample(1)[0,:3,:3].copy()
        p.hand.status(d)
        for i,name in enumerate(('食指','中指','无名指'),1):
            print(name,'S1 至 S4（度）',np.degrees(q[4*i:4*i+4]).round(2))
        reason = wrist_envelope(arm.data)
    # Close both subscriptions before CPU-intensive offline planning.
    print('下一次倒手腕部预检', reason or '包络通过')
    print(MOUNT_LABEL)
    try:
        paths(q,r)
    except ValueError as exc:
        if '无名指' in str(exc):
            preview_ring(q,r)
        raise
    if reason:
        raise SystemExit(1)
    print('X/Y 三指轨迹规划通过，仅检查手指运动学，未使能、未发送动作。')


if __name__ == '__main__':
    try:
        check_live()
    except (ValueError,RuntimeError) as exc:
        raise SystemExit(str(exc)) from None
