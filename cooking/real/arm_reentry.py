"""One B-only IMP_JOINT -> IDLE -> IMP_JOINT transaction, with injected I/O."""
from collections import deque
import time
import numpy as np

from .arm_k_ramp import FULL, Monitor, settings
from .arm_stiffness import PROJECT_K
from .arm_tracking import StartWindow
from .distance_jog import array
from .flat_home import JOINTS, MAX_MM, MAX_Y, MAX_DEG, error, stationary
from .wuji_air import require
from . import wuji_pair as pair


class SpeedExcursion(RuntimeError):
    """A local raw velocity threshold was reached. Never infer a sensor fault."""


def check_speed(fb):
    qd = array(fb['qd'], (7,))
    axis = int(np.argmax(abs(qd)))
    # The SDK gives feedback velocity, but its unit has not been verified here.
    if abs(qd[axis]) >= .5:
        raise SpeedExcursion(f"J{axis+1} 速度反馈 qd={qd[axis]:+.6f}，程序阈值 |qd| < 0.5，"
                             f"RT 帧 {fb['rt_frame']}，低速标志 {fb['controller_tool']['low_speed_flag']}")


def ratios(tool):
    values = array([tool['vel_ratio'], tool['acc_ratio']], (2,))
    require(np.all((1 <= values) & (values <= 100)), '速度或加速度倍率不在 SDK 范围内')
    return values.tolist()


def mode(fb, expected):
    state = fb['controller_state']
    return (state['cur'] == state['cmd'] == fb['sdk_mode'] == expected and
            (expected == 0 or fb['controller_tool']['imp_type'] == 1))


class Reentry:
    """Keep one physical baseline across prompts, both mode changes and verification."""
    def __init__(self, read, *, clock=time.monotonic):
        self.read, self.clock = read, clock
        self.phase = '未请求切换'
        self.origin = self.last = None
        self.time = None
        self.recent = deque(maxlen=25)
        self.requested = False

    def sample(self):
        start = self.clock()
        fb = self.read()
        self.recent.append(fb)
        now = self.clock()
        require(now-start < .1 and (self.time is None or now-self.time < .1), '监视采样间断')
        self.time = now
        tool = fb['controller_tool']
        require(fb['arm'] == 'B' and fb['controller_state']['err'] == 0, '右臂身份或控制器状态异常')
        require(settings(tool) in (0,FULL), '刚度处于中间值，先核对上次调参记录')
        require(fb['rt_frame'] > 0, '无效 RT 帧')
        if self.last is not None:
            require(fb['rt_frame'] > self.last['rt_frame'] and
                    tool['sg_frame'] >= self.last['controller_tool']['sg_frame'], '反馈帧不连续')
        q = array(fb['q_deg'], (7,))
        p = array(fb['tcp_pose'], (4,4))
        if self.requested:
            check_speed(fb)
        require(tool['low_speed_flag'] == 1, '控制器未确认低速状态')
        delta, mm, deg = error(p)
        require(np.max(abs(q-JOINTS)) < 6 and mm <= MAX_MM and abs(delta[1]) <= MAX_Y and
                deg <= MAX_DEG, '超出平掌悬停 01 局部范围')
        if self.origin is None:
            self.origin = fb
        stationary(p, array(self.origin['tcp_pose'], (4,4)))
        require(np.max(abs(q-self.origin['q_deg'])) < .08, '右臂关节相对切换前位置变化过大')
        original = self.origin['controller_tool']
        for field in ('joint_d','tool_kine','tool_dyna','joint_imp_ffd_ratio'):
            require(np.array_equal(tool[field], original[field]), f'{field} 回读变化')
        self.last = fb
        return fb

    def before_idle(self):
        # This window can authorize leaving impedance only. No live gain change.
        fb = self.sample()
        require(mode(fb, 2), '需要已处于右臂关节阻抗模式')
        t, original = fb['controller_tool'], self.origin['controller_tool']
        require(t['joint_k'] == original['joint_k'] and ratios(t) == ratios(original),
                '准备期间刚度或倍率改变')
        cmd = array(fb['controller_cmd_deg'], (7,))
        require(np.max(abs(cmd-self.origin['controller_cmd_deg'])) < .005, '准备期间控制器目标变化')
        mats = array([fb['tcp_pose'], fb['reference_tcp_pose']], (2,4,4))
        bias = pair.start_sample(mats, fb)
        _, gap, deg = error(*mats)
        require(max(gap, np.linalg.norm(bias)) < 4. and deg < 1., '超出局部回位允许的静态偏差')
        require(np.linalg.cond(array(fb['jacobian'], (6,7))) < 40, '雅可比异常')
        check_speed(fb)
        return fb, (*mats, bias, pair.j2_sample(fb))

    def prepare(self, held=None):
        # A blocking terminal prompt must be followed by a new full stationary window.
        self.time = None
        start = self.clock()
        window, frames = StartWindow(), set()
        while self.clock()-start < 6.:
            fb, row = self.before_idle()
            if held:
                held()
            frames.add(fb['controller_tool']['sg_frame'])
            if window.add(*row) and len(frames) >= 3 and self.clock()-start >= .8:
                return fb
        raise RuntimeError('切换前稳定复核超时')

    def wait_mode(self, desired, held):
        start = self.clock()
        sg_before = self.last['controller_tool']['sg_frame']
        frames = set()
        original = self.origin['controller_tool']
        since = None
        window, guard = StartWindow(), Monitor()
        while self.clock()-start < 5.:
            fb = self.sample()
            held()
            tool, state = fb['controller_tool'], fb['controller_state']
            # FXCommon.h distinguishes raw arm transitions from SDK's generic TRANSFERRING.
            transition = 109 if desired == 0 else 102
            require(state['cur'] in (0,2,transition) and state['cmd'] in (0,2,transition)
                    and fb['sdk_mode'] in (0,2,101),
                    '切换期间出现意外模式')
            if desired == 0:
                require(tool['joint_k'] == original['joint_k'], '进入 IDLE 时刚度发生变化')
            ready = mode(fb, desired) and tool['sg_frame'] > sg_before
            if desired == 2:
                ready = ready and settings(tool) == FULL and ratios(tool) == ratios(original)
            if not ready:
                require(since is None, '模式或参数复核回退')
                continue
            if since is None:
                since = self.clock()
            frames.add(tool['sg_frame'])
            if desired == 0:
                if len(frames) >= 2 and self.clock()-since >= .2:
                    return fb
            else:
                self.phase = '关节阻抗和参数已读回，目标差或稳定性尚未复核'
                # New equilibrium must pass the normal 0.65 mm check before any home test.
                _, _, row = guard.observe(fb)
                if window.add(*row) and len(frames) >= 3 and self.clock()-since >= 1.:
                    return fb
        raise RuntimeError(f'等待模式 {desired} 或参数复核超时')

    def run(self, native, held, log):
        before = self.prepare(held)
        tool = before['controller_tool']
        vel, acc = ratios(tool)
        d = list(tool['joint_d'])
        log('before_idle', before)
        self.before_idle()
        held()
        require(native.current_state(1) == 2 and self.clock()-self.time < .04, '切换前状态变化')
        self.requested = True
        self.phase = '已尝试进入 IDLE，状态未确认'
        # SDK04 timeout=0 submits once. Poll RT/SG so the operator and drift checks stay live.
        rc = native.switch_to_idle(1, 0)
        require(rc == 0, f'IDLE 请求失败，SDK 返回 {rc}')
        idle = self.wait_mode(0, held)
        self.phase = '已确认 IDLE，未请求重新进入关节阻抗'
        log('idle', idle)
        last = self.sample()
        held()
        require(mode(last, 0) and last['controller_tool']['joint_k'] == tool['joint_k']
                and native.current_state(1) == 0 and self.clock()-self.time < .04, 'IDLE 未保持')
        self.phase = '已尝试进入关节阻抗，模式或参数尚未复核'
        rc = native.switch_to_imp_joint_mode(1, 0, vel, acc, list(PROJECT_K), d)
        require(rc == 0, f'关节阻抗请求失败，SDK 返回 {rc}')
        after = self.wait_mode(2, held)
        self.phase = '模式、K/D、倍率及静止偏差已复核'
        log('verified', after)
        return after
