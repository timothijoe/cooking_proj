"""Unloaded hand cycles with explicit gamepad triggers. No arm commands."""
import argparse
from contextlib import ExitStack
import json
import signal
import subprocess
import time
from xml.etree import ElementTree

import numpy as np

from . import wuji_air as hand, wuji_pair as pair
from .gamepad_control import ABS_X, ABS_Y, ABS_RX, ABS_RY, ABS_HAT0X, ABS_HAT0Y, Mapping
from .hand_clearance import check_sweep, pad_heights, MIN_GAP_MM
from .linux_gamepad import LinuxGamepad
from .poses import right_standard
from .poses.cplus import CPLUS_RAD
from .resources import MODEL, require_hardware, w
from .wuji_air import KEYS, MASK, RB, require
from .wuji_cycle import ease, profile
from .wuji_mount import palm_rotation
from .wuji_right import Model

LIFT_MM = 3.
RETREAT_MM = 2.5
STEP_S = 3.0
ACTIVE = slice(4, 16)
PRESET_S = 15.
PRESET_KEY = 304  # A
FULL = [1]*20
SETTLE_RAD = .015
MIDDLE_S1 = 8  # r_middle_finger_mcp_flex in SDK order
ORANGE_MIDDLE_S1_DEG = 1.
PINKY_S1 = 16  # r_pinky_mcp_flex in SDK order
PINKY_S1_RAD = np.deg2rad(1.)
QUICK_PRESET_S = 3.
QUICK_STEP_S = .75
QUICK_MAX_DT = .010
QUICK_MAX_STEP = .0048  # rad per command, independent of controller gains


def timing(preset, quick):
    """Nominal seconds and reference speed cap in radians/s."""
    if quick:
        return (QUICK_PRESET_S, np.deg2rad(20.)) if preset else (QUICK_STEP_S, np.deg2rad(27.))
    return (PRESET_S, np.deg2rad(4.)) if preset else (STEP_S, None)


def plan(q, rotation, *, cplus=False, quick=False, report=False, repeat=False, coupled=None, tcp_y_mm=None,
         height_mode=False, manual_preset=False, orange=False):
    """Optional full-hand preset followed by two alternating steps at a fixed wrist."""
    require(not quick or cplus, '快档仅支持完整 C+')
    require(not repeat or quick, '重复观察仅用于 C+ 快档')
    q = np.asarray(q, dtype=float)
    require(q.shape == (20,) and np.isfinite(q).all(), '右手反馈无效')
    if not cplus:
        recorded = np.asarray(right_standard()['right_hand']['q_rad'])
        require(np.max(abs(q-recorded)) < np.deg2rad(1.), '原版三指起姿偏离悬空参考，未使能')
        return _walk(q, rotation)
    rotation = np.asarray(rotation, dtype=float)
    require(rotation.shape == (3,3) and np.isfinite(rotation).all() and
            np.allclose(rotation.T@rotation,np.eye(3),atol=1e-5) and np.linalg.det(rotation)>.999,
            '右腕朝向无效')
    goal = np.asarray(CPLUS_RAD)
    if orange:
        from .orange_profile import goal as orange_goal
        require(manual_preset and coupled is not None, '弧形预摆仅用于 V5-B 联动')
        goal = orange_goal()
    if np.max(abs(goal-q)) >= np.deg2rad(30.):
        raise RuntimeError('C+ 预摆变化达到 30°，未使能。'+joint_error(q, goal, slice(None)))
    blend = np.array([ease(k/100) for k in range(101)])[:, None]
    approach = q+blend*(goal-q)
    approach[-1] = goal
    if coupled is not None:
        require(quick and not repeat and coupled.shape == (2,101,20)
                and np.array_equal(coupled[0,0], goal) and np.array_equal(coupled[-1,-1], goal)
                and np.allclose(coupled[0,-1],coupled[1,0],atol=1e-9,rtol=0)
                and np.max(abs(coupled-goal)) < np.deg2rad(8.), '联动轨迹无效')
    paths = np.concatenate((approach[None], _walk(goal, rotation) if coupled is None else coupled))
    if repeat:
        # Reset the three fingers together at the end of each unloaded cycle.
        # Use the same time law, speed and clearance checks as the walk.
        end = paths[-1,-1]
        back = end+blend*(goal-end)
        back[-1] = goal
        paths = np.concatenate((paths, back[None]))
    names = right_standard()['right_hand']['joint_names']
    root = ElementTree.parse(MODEL)
    for j, name in enumerate(names):
        limit = root.find(f"joint[@name='{name}']/limit")
        require(limit is not None and np.all(paths[:,:,j] > float(limit.get('lower'))+.03)
                and np.all(paths[:,:,j] < float(limit.get('upper'))-.03), f'{name} 接近限位')
    # Coupled half-steps follow measured wrist travel and use a per-command slew cap.
    for i, path in enumerate(paths if coupled is None else paths[:1]):
        duration, cap = timing(i == 0, quick)
        if cap is not None:
            require(np.max(abs(np.diff(path, axis=0)))*100/duration < cap, '手指参考速度超界')
    if manual_preset:
        require(height_mode and coupled is not None and quick and cplus and tcp_y_mm is not None,
                '低位预摆仅适用于手动调高联动')
        samples, height = check_sweep(paths,rotation,tcp_y_mm=tcp_y_mm,manual_preset=True)
    else:
        samples, height = (check_sweep(paths, rotation) if tcp_y_mm is None else
                           check_sweep(paths, rotation, tcp_y_mm=tcp_y_mm))
    if report:
        action = '当前高度单轮倒手' if manual_preset else '悬空调高' if height_mode else '倒手'
        print(f'实测起姿 → C+ → {action}检查通过，共 {samples} 点。'
              f'模型间距检查 {MIN_GAP_MM:g} mm，海绵平面净空下界 {height:.1f} mm。'
              '未检查现场物体，尚未使能。', flush=True)
    return paths


def _walk(q, rotation):
    model = Model()
    transform = palm_rotation(rotation)
    start = q.copy()
    paths = []
    for group in ((1,), (2, 3)):
        path = np.tile(start, (101, 1))
        for finger in group:
            sl = slice(4*finger, 4*finger+4)
            p0 = model.fk(finger, q[sl])
            for k in range(1, 101):
                back, up = profile(k/100)
                target = np.array([0., LIFT_MM*up, RETREAT_MM*back])
                dist = np.linalg.norm(target)
                model.toward_wrist = transform.T @ target / dist
                path[k, sl] = model.step(finger, q[sl], dist)
                actual = transform @ (model.fk(finger, path[k, sl])-p0)
                require(np.linalg.norm(actual-target) < .025, '指端逆解误差过大')
            for j, (_, _, spec) in enumerate(model.chain[finger][:4]):
                v = path[:, 4*finger+j]
                require(np.all((v > spec[1]+.03) & (v < spec[2]-.03)), '手指接近限位')
        require(np.max(abs(path-q)) < np.deg2rad(8.), '手指增量达到 8°')
        require(np.max(abs(np.diff(path, axis=0))) < .01, '轨迹相邻点变化过大')
        start = path[-1].copy()
        paths.append(path)
    return np.array(paths)


class StationaryArm:
    """Observe the existing receiver. Forbid competing senders and changes in pose."""
    def __init__(self):
        self.frame = 0
        self.base = None
        self.standard = right_standard()

    def verify(self, fb, publishers, now_ns):
        require(publishers == (1, 0, 0), '右臂反馈非唯一，或检测到控制发送端')
        require(fb['rt_frame'] > self.frame and 0 <= now_ns-fb['host_ns'] < 80_000_000,
                '右臂反馈过期或帧号未递增')
        self.frame = fb['rt_frame']
        poses = pair.pose(fb)
        require(not fb.get('walk_tag') and fb.get('schema') == 'omi-sdk04-feedback-v1',
                '右臂存在步进请求或反馈格式无效')
        joints = np.asarray(fb['q_deg'])
        require(joints.shape == (7,) and np.max(abs(joints-self.standard['q_deg'])) < .5,
                '右臂关节偏离悬空参考')
        tcp = np.asarray(self.standard['tcp_pose'])
        require(np.linalg.norm(poses[0,:3,3]-tcp[:3,3]) < 2. and
                np.linalg.norm(poses[0,:3,:3]-tcp[:3,:3]) < .012, '右腕偏离悬空参考')
        if self.base is None:
            self.base = poses.copy(), joints.copy()
        origin, before = self.base
        require(np.max(abs(joints-before)) < .15 and
                np.max(np.linalg.norm(poses[:,:3,3]-origin[:,:3,3], axis=1)) < 1. and
                np.max(np.linalg.norm(poses[:,:3,:3]-origin[:,:3,:3], axis=(1,2))) < .006,
                '右臂或腕部参考发生变化')
        return poses[0,:3,:3]


def observer(stack):
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from .receiver_preflight import inspect_receiver

    ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(ros.shutdown)
    node = ros.create_node('fingers_only_observer', enable_rosout=False, start_parameter_services=False)
    stack.callback(node.destroy_node)
    inspect_receiver(pair.TOPIC, require_connected=True, expected_manual_rate=10.,
                     expected_limits=(100., .25), existing_node=node)
    state = StationaryArm()
    frames = []
    node.create_subscription(String, pair.FB, lambda msg: frames.append(json.loads(msg.data)), 1)

    def sample(timeout=.04):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            ros.spin_once(node, timeout_sec=.005)
            if frames:
                fb = frames.pop()
                if fb['rt_frame'] == state.frame:
                    continue
                pubs = tuple(node.count_publishers(t) for t in (pair.FB, pair.TOPIC, pair.POLICY))
                rotation = state.verify(fb, pubs, time.time_ns())
                sample.tcp = np.asarray(fb['tcp_pose'], dtype=float)
                return rotation
        raise RuntimeError('没有新鲜右臂反馈')
    return sample


class OffCenter(RuntimeError):
    """Recoverable only in disabled preflight and while waiting for a fresh RB."""


def buttons(pad, *, manual_idle=False):
    held, down = hand.controls(pad)
    require({RB, *KEYS}.issubset(pad.button_map), '缺少 RB / X / Y')
    allowed = {RB, *KEYS}
    if getattr(pad, 'cplus', False):
        require(PRESET_KEY in pad.button_map, '缺少 A 键')
        allowed.add(PRESET_KEY)
    if manual_idle or getattr(pad,'height_speed_button',False):
        allowed.add(310)  # LB, only while in the manual height loop
    require((held | down) <= allowed, '按下了其他按键')
    presses = [k for k, v, initial in pad.button_events if v and not initial]
    require(len(presses) == len(down), '重复按键')
    # Only button-only senders opt in. Ignore analog deflection,
    # never stick clicks, D-pad, triggers or button-release events.
    ignore_sticks = getattr(pad, 'cplus_repeat_buttons_only', False)
    axes = pad.axes
    if ignore_sticks:
        axes = {k: v for k, v in axes.items() if k not in (ABS_X, ABS_Y, ABS_RX, ABS_RY)}
    if manual_idle or getattr(pad,'height_active',False):
        # Only the height loop and its idle dispatcher call direction() on
        # both raw axes. Preset, exchange and home still require a neutral hat.
        axes = {k:v for k,v in axes.items() if k not in (ABS_HAT0X,ABS_HAT0Y)}
    action = Mapping().action(axes)
    issues = {}
    for value, (k, label) in zip(action, ((4,'右摇杆上下'), (3,'右摇杆左右'),
                                        (17,'方向键上下'), (0,'左摇杆左右'),
                                        (1,'左摇杆上下'), (16,'方向键左右')), strict=True):
        if value:
            issues[label] = pad.axes[k]
    for k, label in ((2, 'LT'), (5, 'RT')):
        if not pad.axes.get(k, -1.) < -.8:
            issues[label] = pad.axes[k]
    if issues:
        details = '、'.join(f'{name} {value:+.3f}' for name, value in issues.items())
        hint = '请松开方向键和扳机' if ignore_sticks else '请回中并松开扳机'
        raise OffCenter(f'{details}，{hint}')
    return held, down


class ReleasedRB(RuntimeError):
    """The operator released the hold-to-run button."""


def guarded(pad):
    held, down = buttons(pad)
    if RB not in held or pad.rb_released or RB in down:
        raise ReleasedRB('RB 已松开或重新按下')
    return held-{RB}, down-{RB}


def neutral_preflight(pad, sample, states, diag, angles, quick):
    """Collect one uninterrupted idle window. An early button cannot arm the hand."""
    names = {RB: 'RB', PRESET_KEY: 'A', KEYS[0]: 'X', KEYS[1]: 'Y'}
    hint = ('本档忽略左右摇杆偏移' if getattr(pad, 'cplus_repeat_buttons_only', False)
            else '摇杆回中')
    print(f'手柄预检，暂时不要按 RB。松开所有按键和扳机，{hint}。', flush=True)
    intervals = []
    blocked = set()
    tick = time.monotonic()
    deadline = tick+30.
    while len(intervals) < (100 if quick else 25):
        require(time.monotonic() < deadline, '手柄预检等待松键超时，未使能')
        sample()
        hand.status(diag)
        actual = hand.position(states)
        if quick or getattr(pad, "cplus", False):
            require(np.max(abs(actual-angles)) < .01, '预检期间手型变化，未使能')
        try:
            held, down = buttons(pad)
        except OffCenter as exc:
            if blocked != 'axes':
                print(f'预检检测到 {exc}。恢复后自动重新检查，尚未使能。', flush=True)
            blocked = 'axes'
            intervals.clear()
            tick = None
            continue
        pressed = held | down
        if pressed:
            if pressed != blocked:
                keys = '+'.join(names[k] for k in sorted(pressed))
                print(f'预检检测到 {keys}，请松开。松开后自动重新检查，尚未使能。', flush=True)
            blocked = pressed
            intervals.clear()
            tick = None
            continue
        now = time.monotonic()
        if tick is not None:
            intervals.append(now-tick)
        tick = now
        blocked = set()
    return intervals


def wait_rb(pad, sample, states, diag):
    neutral = None
    recovering = False
    centered_since = None
    deadline = time.monotonic()+30.
    while time.monotonic() < deadline:
        sample()
        hand.status(diag)
        hand.position(states)
        try:
            held, down = buttons(pad)
        except OffCenter as exc:
            if not recovering:
                print(f'尚未使能。{exc}。松开全部按键，等再次就绪后重新按 RB。', flush=True)
            neutral = False
            recovering = True
            centered_since = None
            continue
        if recovering:
            # A press during recovery must never arm the hand, even after recentering.
            if held or down:
                centered_since = None
                continue
            now = time.monotonic()
            if centered_since is None:
                centered_since = now
            if now-centered_since < .25:
                continue
            recovering = False
        if neutral and held == down == {RB} and not pad.rb_released:
            return
        if not neutral and not (held or down):
            print('手柄就绪，现在单独按住 RB，等待动作提示。', flush=True)
        elif down or (held and neutral is not False):
            print('请先松开所有按键，等手柄就绪提示。', flush=True)
        neutral = not (held or down)
    raise RuntimeError('等待 RB 超时')


def joint_error(actual, target, active):
    indices = np.arange(20)[active]
    i = int(indices[np.argmax(abs(actual[active]-target[active]))])
    name = ('拇指', '食指', '中指', '无名指', '小指')[i//4]
    return (f'{name} S{i%4+1}，目标 {np.degrees(target[i]):.2f}°，'
            f'反馈 {np.degrees(actual[i]):.2f}°，偏差 {np.degrees(actual[i]-target[i]):+.2f}°')


def height_report(q, sample):
    if not hasattr(sample, 'tcp'):
        return ''
    index, middle, ring = pad_heights(q, sample.tcp)
    return (f' 相对模型海绵平面的指腹高度估计（mm）食 {index:.2f}、中 {middle:.2f}、无名 {ring:.2f}，'
            f'食指相对中指 {index-middle:+.2f} mm（正值较高）。')


def settle_limits(full, one_x, *, orange=False):
    limits = np.full(20, SETTLE_RAD if full else .025)
    if one_x:
        limits[PINKY_S1] = PINKY_S1_RAD
        if full and orange:
            limits[MIDDLE_S1] = np.deg2rad(ORANGE_MIDDLE_S1_DEG)
    return limits


def segment(path, key, target, poll, send, clock=None, *, full=False, quick=False, one_x=False,
            returning=False, preset_requested=False, pacer=None, orange=False):
    require(not quick or full, '快档仅支持完整 C+')
    require(not one_x or quick, '单击 X 整轮仅用于 C+ 快档')
    continuation = key is None
    require(not returning or (continuation and one_x), '回到 C+ 需要整轮模式')
    if continuation:
        require(full and quick and np.array_equal(target, path[0]), '自动交接起点不连续')
    clock = clock or time.monotonic
    active = slice(None) if full else ACTIVE
    preset = key == PRESET_KEY
    require(not preset_requested or (preset and one_x and quick), '预摆触发方式错误')
    require(pacer is None or preset_requested, '跟踪调速仅用于联动预摆')
    stage = {PRESET_KEY: 'A 预摆', KEYS[0]: 'X 食指', KEYS[1]: 'Y 中指和无名指',
             None: '自动交接中指和无名指'}[key]
    if returning:
        stage = '三指回到 C+'
    duration, speed = timing(preset, quick)
    motion_end = None
    peak_error = 0.
    elapsed = 0.
    limits = settle_limits(full, one_x, orange=orange)
    outside = np.zeros(20, dtype=int)
    hold_s = .5 if preset else .25
    longest = 0.
    best_error = float('inf')
    released = False
    ready = False
    started = settled = None
    last = clock()
    deadline = last+15.
    while clock() < deadline:
        held, down, actual = poll()
        now = clock()
        require(0 <= now-last < (.04 if quick else .08), '手指控制更新超时')
        dt, last = now-last, now
        error = np.max(abs(actual[active]-target[active]))
        rate = 1. if pacer is None else pacer.advance(now,target,actual,error)
        if not error < .04:
            raise RuntimeError(f'{stage} 跟踪偏差过大。{joint_error(actual, target, active)}')
        if preset and started is None:
            require(error < .025, '等待 A 时手型变化，取消预摆')
            if preset_requested:
                require(not held and not down, '预摆开始时只保持 RB')
                started = now
                deadline = now+duration+3.
        if full and not preset:
            require(np.max(abs(actual-CPLUS_RAD)) < np.deg2rad(8.), '倒手反馈超界')
            within = abs(actual-target) < limits
            if not (within[:4].all() and within[16:].all()):
                fixed = np.r_[0:4,16:20]
                raise RuntimeError('拇指或小指未保持 C+。'+joint_error(actual,target,fixed[~within[fixed]]))
            if started is None:
                if not within.all():
                    raise RuntimeError('等待按键时手型变化。'+joint_error(actual,target,~within))
        if continuation:
            # The first half already required X release and a settled index.
            # Poll again before starting, then allow only the deadman throughout.
            require(not held and not down, '自动交接期间只能保持 RB')
            if started is None:
                started = now
                deadline = now+duration+3.
        else:
            require(held <= {key} and down <= {key}, '按键顺序错误')
        if down:
            require(ready and started is None, '重复按键或上一步未松键')
            started = now
            deadline = now+duration+3.
        if not held and not down:
            ready = True
            if started is not None:
                released = True
        elif down and not held:
            # Both edges may be consumed in a single gamepad poll.
            released = True
        if started is not None:
            peak_error = max(peak_error, error)
            # In quick mode all joints share one phase. Discard time lost to late
            # feedback instead of skipping ahead or clipping joints separately.
            if now > started:
                if quick:
                    elapsed += rate*min(dt, QUICK_MAX_DT)
                else:
                    elapsed += min(dt, .020) if preset else dt
            phase = min(100., elapsed*100/duration)
            k = min(99, int(phase))
            goal = path[-1] if phase == 100 else path[k]+(phase-k)*(path[k+1]-path[k])
            if preset or quick:
                packet_cap = QUICK_MAX_STEP if quick else .0015
                require(np.max(abs(goal-target)) <= min(packet_cap, speed*dt)+1e-10,
                        '手指指令速度超界')
                target[:] = goal
            else:
                target += np.clip(goal-target, -.0015, .0015)
            if phase == 100 and np.max(abs(path[-1]-target)) < 1.e-7:
                if motion_end is None:
                    motion_end = now
                residual = abs(actual[active]-target[active])
                best_error = min(best_error, residual.max())
                outside[active] += residual >= limits[active]
                if np.all(residual < limits[active]):
                    if settled is None:
                        settled = now
                    longest = max(longest, now-settled)
                    if now-settled >= hold_s and not held:
                        if quick:
                            print(f'轨迹发送用时 {motion_end-started:.2f} 秒，'
                                  f'反馈相对上一帧目标最大偏差 {np.degrees(peak_error):.2f}°。', flush=True)
                        return actual.copy()
                else:
                    settled = None
        send(target)
    if started is None:
        raise RuntimeError(f'{stage} 等待按键超时，未启动该段')
    if motion_end is None:
        raise RuntimeError(f'{stage} 到位超时，轨迹未发完，进度 {phase:.1f}%')
    if continuation:
        button_state = '自动交接'
    else:
        button_state = '已松键' if released else '未检测到松键'
    names = ('拇指', '食指', '中指', '无名指', '小指')
    blocked = '、'.join(f'{names[i//4]} S{i%4+1} {outside[i]} 帧'
                       for i in np.flatnonzero(outside)) or '无'
    raise RuntimeError(
        f'{stage} 到位超时，{button_state}，轨迹已发完。'
        f'末帧最大偏差关节为{joint_error(actual, target, active)}。'
        f'复核期间最大关节偏差最低 {np.degrees(best_error):.2f}°，'
        f'复核超差统计为 {blocked}。全部达标最长持续 {longest:.3f} 秒，'
        f'要求 {hold_s:g} 秒。')


def trial(h, states, diag, pad, sample, *, cplus=False, quick=False, checked=None, one_x=False,
          repeat=False, coupled=None, preset_requested=False):
    require(coupled is None or (one_x and quick and cplus and not repeat), '单轮联动入口错误')
    require(not repeat or one_x, '重复观察需要单击 X 整轮模式')
    require(not one_x or (cplus and quick), '单击 X 整轮仅用于 C+ 快档')
    pad.cplus = cplus
    mask = FULL if cplus else MASK
    # The SDK sends one whole-device request without a mask. A partial mask
    # requires sequential requests. Verify every joint either way.
    selection = {} if cplus else {'joints': MASK}
    label = '五指' if cplus else '三指'
    if preset_requested:
        require(coupled is not None and getattr(coupled.arm,'position_combo',False)
                and guarded(pad)==(set(),set()), '常驻预摆只允许持续按住 RB')
    else:
        wait_rb(pad, sample, states, diag)
    q = hand.position(states)
    if quick or (cplus and checked is not None):
        require(checked is not None and np.max(abs(q-checked)) < .01,
                '本次预检后手型变化，未使能。请松键后重新运行')
    options = {} if coupled is None else dict(coupled=coupled.table, tcp_y_mm=coupled.low_y)
    orange = bool(getattr(coupled, 'orange', False))
    if orange:
        options['orange'] = True
    height_mode = getattr(getattr(coupled,'arm',None),'height_mode',False)
    paths = plan(q, sample(), cplus=cplus, quick=quick, report=cplus, repeat=repeat,
                 height_mode=height_mode, manual_preset=getattr(coupled,'manual_preset',False), **options)
    hand.status(diag)
    require(np.max(abs(hand.position(states)-q)) < .01, '规划期间手型变化')
    sample()
    require(guarded(pad) == (set(), set()), '就绪前只保持 RB')
    target = q.copy()
    walking = None if cplus else q
    goal = paths[0,-1] if cplus else np.asarray(CPLUS_RAD)
    pub = h.joint_command().publish()

    def send(values):
        require(np.isfinite(values).all(), '手指目标无效')
        if walking is None:
            require(np.all(values >= np.minimum(q, goal)-1e-10) and
                    np.all(values <= np.maximum(q, goal)+1e-10), '预摆超出起点至 C+ 范围')
        else:
            require(np.max(abs(values-walking)) < np.deg2rad(8.), '手指目标超界')
            if cplus:
                require(np.array_equal(values[:4], goal[:4]) and
                        np.array_equal(values[16:], goal[16:]), '拇指或小指目标变化')
        pub.send([w.JointCommand(float(v), 0., 0.) for v in values])

    last_poll = None

    def poll():
        nonlocal last_poll
        before = time.monotonic()
        sample()
        after_arm = time.monotonic()
        hand.status(diag, True, timeout=.04, mask=mask)
        after_diag = time.monotonic()
        actual = hand.position(states)
        after_hand = time.monotonic()
        try:
            held, down = guarded(pad)
        except OffCenter as exc:
            if orange and walking is None:
                raise OffCenter(f'A 预摆尚未通过到位复核，{exc}。请等「C+ 调高就绪」再按方向键。') from exc
            raise
        if one_x:
            now = time.monotonic()
            if last_poll is not None and now-last_poll >= .04:
                raise RuntimeError(f'整轮控制更新超时 {(now-last_poll)*1000:.1f} ms。'
                    f'上次轮询后处理 {(before-last_poll)*1000:.1f}，臂反馈 {(after_arm-before)*1000:.1f}，'
                    f'手诊断 {(after_diag-after_arm)*1000:.1f}，手反馈 {(after_hand-after_diag)*1000:.1f}，'
                    f'手柄 {(now-after_hand)*1000:.1f} ms')
            last_poll = now
        return held, down, actual

    try:
        require(guarded(pad) == (set(), set()), '使能前输入改变')
        send(q)
        h.enable(**selection)
        require(guarded(pad) == (set(), set()), '使能时输入改变')
        hand.status(diag, True, mask=mask)
        if cplus:
            sample()
            require(np.max(abs(hand.position(states)-q)) < .025, '五指使能后起姿偏差过大')
            require(guarded(pad) == (set(), set()), '就绪前只保持 RB')
            send(q)
            seconds, _ = timing(True, quick)
            hint = '已收到 A，保持 RB' if preset_requested else '保持 RB，单击并松开 A'
            prompt = '等待调高就绪。' if height_mode else '等到位再按 X。'
            if getattr(coupled,'pacer',None):
                print(f'{hint}，弧形预摆约 {seconds:g} 秒，跟踪滞后时减速或短暂停留。看到「C+ 调高就绪」前只保持 RB，提前按方向键会中止。',flush=True)
            else:
                print(f'{hint}，五指约 {seconds:g} 秒摆到 C+。{prompt}', flush=True)
            walking = segment(paths[0], PRESET_KEY, target, poll, send, full=True, quick=quick, one_x=one_x,
                              preset_requested=preset_requested,pacer=getattr(coupled,"pacer",None),
                              orange=orange)
            paths = paths[1:]
            require(np.all(abs(walking-goal) < settle_limits(True, one_x, orange=orange)) and
                    np.max(abs(paths-walking)) < np.deg2rad(8.), 'C+ 到位复核未通过')
            print('C+ 五指已到位，当前最大偏差 %.2f°。' % np.degrees(abs(walking-goal).max())
                  + height_report(walking, sample), flush=True)
        if coupled is not None:
            return coupled.exchange(poll, send, target)
        if repeat:
            count = 0
            while True:
                require(np.array_equal(target, goal) and
                        np.all(abs(walking-goal) < settle_limits(True, True)) and
                        np.max(abs(paths-walking)) < np.deg2rad(8.), '下一轮起点复核未通过')
                print(f'第 {count+1} 轮就绪。保持 RB，单击并松开 X。松开 RB 退出。', flush=True)
                segment(paths[0], KEYS[0], target, poll, send, full=True, quick=True, one_x=True)
                segment(paths[1], None, target, poll, send, full=True, quick=True, one_x=True)
                print('两组已到位，三指正在回到 C+。请只保持 RB。', flush=True)
                walking = segment(paths[2], None, target, poll, send, full=True, quick=True,
                                  one_x=True, returning=True)
                count += 1
                print(f'第 {count} 轮完成，已回到 C+。' + height_report(walking, sample), flush=True)
        for i, key in enumerate(KEYS):
            if one_x and i == 0:
                print('保持 RB，单击并松开 X 完成一轮。食指到位后自动接中指和无名指，不按 Y。', flush=True)
            elif one_x:
                key = None
                print('食指复核通过，自动接中指和无名指。只保持 RB。', flush=True)
            else:
                print('保持 RB，单击并松开 '+('X 食指' if not i else 'Y 中指和无名指'), flush=True)
            if cplus:
                segment(paths[i], key, target, poll, send, full=True, quick=quick, one_x=one_x)
            else:
                segment(paths[i], key, target, poll, send)
        print(f'一轮完成，正在退出{label}使能。', flush=True)
    except ReleasedRB:
        if not repeat:
            raise
        print('已检测到 RB 松开，停止发送动作并退出五指使能。', flush=True)
    finally:
        try:
            h.disable(**selection)
            hand.status(diag)
            print('已回读确认右手失能。' if preset_requested else '已回读确认右手失能，松开按键。', flush=True)
        except BaseException:
            print('失能未确认，请使用独立急停。', flush=True)
            h.emergency_stop()
            raise
        finally:
            pub.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trial', action='store_true')
    parser.add_argument('--cplus', action='store_true')
    parser.add_argument('--quick', action='store_true')
    parser.add_argument('--one-x', action='store_true')
    parser.add_argument('--repeat', action='store_true')
    args = parser.parse_args()
    live, cplus = args.trial, args.cplus
    if args.quick and not cplus:
        parser.error('--quick 仅用于 --cplus')
    if args.one_x and not args.quick:
        parser.error('--one-x 仅用于 C+ 快档')
    if args.repeat and not args.one_x:
        parser.error('--repeat 仅用于 --one-x')
    label = '五指 C+ 预摆和' if cplus else '三指'
    require_hardware()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if live:
        token = 'QUICK' if args.quick else ('CPLUS' if cplus else 'AIR')
        if args.repeat:
            token = 'REPEAT'
            print('C+ 悬空观察，A 预摆一次，每次单击 X 交替一轮并自动回到 C+。松开 RB 退出。')
        elif args.one_x:
            token = 'ONCE'
            print(f'C+ 快档，A 预摆 {QUICK_PRESET_S:g} 秒。单击 X 自动完成两段，各 {QUICK_STEP_S:g} 秒，全程保持 RB。')
            print(f'到位容差：小指 S1 {np.degrees(PINKY_S1_RAD):.2f}°，其余关节 {np.degrees(SETTLE_RAD):.2f}°。')
        elif args.quick:
            print(f'C+ 快档，A 预摆 {QUICK_PRESET_S:g} 秒，X、Y 各 {QUICK_STEP_S:g} 秒。')
        action = '逐次按 X 悬空倒手' if args.repeat else '悬空一轮'
        require(input(f'仅右手{label}{action}。确认双臂静止、五指全程净空、无其他控制程序发送动作、'
                      f'人员离开工作区、独立急停和右手独立停止措施可用，输入 {token}：').strip() == token, '取消')
        print('正在检查网络和设备，请保持松键，看到“手柄就绪”后再按 RB。', flush=True)
    with ExitStack() as stack:
        pad = LinuxGamepad()
        pad.cplus = cplus
        stack.callback(pad.close)
        require(subprocess.run(['fuser', '-s', pad.path]).returncode == 1, '手柄已被占用')
        if live:
            pair.network_check()
        else:
            print('只读检查设备反馈、初始姿态和规划。现场试验另需通过网络时延检查。')
        h, states, diag = pair.open_right_hand(stack, observe_only=not live)
        sample = observer(stack)
        rotation = sample(4.)
        angles = hand.position(states)
        planned = plan(angles, rotation, cplus=cplus, quick=args.quick, report=cplus, repeat=args.repeat)
        if cplus:
            print('C+ 预摆最大变化 %.2f°，倒手相对 C+ 最大变化 %.2f°。尚未使能。' %
                  (np.degrees(abs(planned[0]-angles).max()), np.degrees(abs(planned[1:]-CPLUS_RAD).max())))
        else:
            print('三指离线规划通过，最大关节变化 %.2f°。尚未使能。' % np.degrees(abs(planned-angles).max()))
        intervals = neutral_preflight(pad, sample, states, diag, angles, args.quick)
        if args.quick:
            period = np.mean(intervals)
            factor = period / np.mean(np.minimum(intervals, QUICK_MAX_DT))
            print(f'只读循环 {1/period:.0f} Hz，按当前反馈估算，预摆 {factor*QUICK_PRESET_S:.2f} 秒，'
                  f'每组倒手 {factor*QUICK_STEP_S:.2f} 秒，不含复核。')
            require(max(intervals) < .04 and factor < 1.5, '反馈节奏不适合快档，未使能')
        if live:
            trial(h, states, diag, pad, sample, cplus=cplus, quick=args.quick, checked=angles,
                  one_x=args.one_x, repeat=args.repeat)
        else:
            print('只读核对完成，不发送指令。')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, KeyboardInterrupt) as exc:
        raise SystemExit(f'退出。请松键。{exc}') from None
