"""Offline-testable B-arm gain ramps with injected feedback and writer."""
import time

import numpy as np

from .arm_stiffness import (BACKUP_D, BACKUP_K, PROJECT_K, FIRM_K, FIRM_D,
                            check_firm_range, check_unloaded)
from .arm_tracking import StartWindow
from .distance_jog import array
from .flat_home import JOINTS, MAX_MM, MAX_Y, MAX_DEG, error, stationary
from .wuji_air import require
from . import wuji_pair as pair

# Percentages identify recoverable intermediate profiles, not a fixed number of writes.
FULL = 100
# Local commissioning choice, not a rated torque limit or measured actuator torque.
SPRING_STEP_NM = .05
# SG is independent of RT and normally updates about twice a second.
ACK_TIMEOUT = 2.
MAX_POLL = .10


def profile(i, start=BACKUP_K, target=PROJECT_K):
    # Runtime K is serialized as 7 floats. Reproduce the SDK's 9-place readback.
    require(0 <= i <= FULL, '刚度步号越界')
    t = i / FULL
    k = start + np.subtract(target, start) * t
    return [round(float(x), 9) for x in k.astype(np.float32)]


PROFILES = [profile(i) for i in range(FULL+1)]
FIRM_PROFILES = [(profile(i, BACKUP_K, FIRM_K), profile(i, BACKUP_D, FIRM_D))
                 for i in range(FULL+1)]


def next_profile(current, goal, joint_error, *, firm=False):
    """Largest increment whose estimated change in K*error fits the per-write budget."""
    err = array(joint_error, (7,))
    require(0 <= current <= FULL and goal in (0, FULL), '刚度起点或目标无效')
    for i in range(goal, current, 1 if current > goal else -1):
        if firm:
            k, d = FIRM_PROFILES[i]
            old_k, old_d = FIRM_PROFILES[current]
            if np.max(abs(np.subtract(d, old_d))) > .02:
                continue
        else:
            k, old_k = PROFILES[i], PROFILES[current]
        if np.max(abs(np.subtract(k, old_k)*err)) <= SPRING_STEP_NM:
            return i
    raise RuntimeError('刚度调整余量不足')


def settings(tool, *, firm=False):
    d = array(tool['joint_d'], (7,))
    k = array(tool['joint_k'], (7,))
    if not firm:
        require(np.array_equal(d, BACKUP_D), '阻尼与原备份不同，停止，未写阻尼')
    require(np.allclose(array(tool['tool_kine'], (6,)), 0, atol=1e-8) and
            np.allclose(array(tool['tool_dyna'], (10,)), pair.TOOL, atol=1e-8, rtol=1e-6),
            '右手负载或 TCP 与核对值不同')
    require(tool['sg_frame'] > 0, 'SG 帧无效')
    if firm:
        check_firm_range(k, d)
        try:
            return FIRM_PROFILES.index((k.tolist(), d.tolist()))
        except ValueError:
            raise RuntimeError('K/D 未成对匹配原备份或偏硬档路径，禁止覆盖') from None
    try:
        return PROFILES.index(k.tolist())
    except ValueError:
        raise RuntimeError(f'未知刚度 {k.tolist()}，禁止覆盖') from None


def summary(tool):
    return (f"右臂 K {np.round(tool['joint_k'], 4).tolist()}，"
            f"D {np.round(tool['joint_d'], 6).tolist()}")


class Monitor:
    """Compare every sample to one fixed baseline, including across the operator prompt."""
    def __init__(self, *, firm=False):
        self.firm = firm
        self.first = self.last = None

    def observe(self, fb):
        state = fb['controller_state']
        require(state['cur'] == state['cmd'] == 2 and state['err'] == 0,
                f'需要无故障的关节阻抗模式，实测 {state}')
        require(fb.get('arm') == 'B', '调参只接受右臂 B 反馈')
        index = settings(fb['controller_tool'], firm=self.firm)
        mats = array([fb['tcp_pose'], fb['reference_tcp_pose']], (2,4,4))
        actual, ref = mats
        bias = pair.start_sample(mats, fb)
        gap = np.linalg.norm(ref[:3,3]-actual[:3,3])
        check_unloaded({'gap_mm': max(gap, np.linalg.norm(bias))})
        q = array(fb['q_deg'], (7,))
        cmd = array(fb['controller_cmd_deg'], (7,))
        require(np.max(abs(array(fb['qd'], (7,)))) < .5, '右臂关节速度过大')
        delta, mm, deg = error(actual)
        require(np.max(abs(q-JOINTS)) < 6 and mm <= MAX_MM and abs(delta[1]) <= MAX_Y
                and deg <= MAX_DEG, '超出平掌悬停 01 附近的局部范围')
        require(np.linalg.cond(array(fb['jacobian'], (6,7))) < 40, '雅可比异常')
        rt, sg = fb['rt_frame'], fb['controller_tool']['sg_frame']
        require(rt > 0, 'RT 帧无效')
        if self.last is not None:
            prev_rt, prev_sg, prev_i = self.last
            require(rt > prev_rt and sg >= prev_sg, 'RT 或 SG 反馈未按序更新')
            require(sg != prev_sg or index == prev_i, '同一 SG 帧的刚度不一致')
        if self.first is None:
            self.first = actual.copy(), q.copy(), cmd.copy()
        p0, q0, cmd0 = self.first
        stationary(actual, p0)
        require(np.max(abs(q-q0)) < .08, '关节相对起点变化过大')
        require(np.max(abs(cmd-cmd0)) < .005, '控制器关节目标变化')
        self.joint_error = cmd-q
        self.last = rt, sg, index
        return index, sg, (actual, ref, bias, pair.j2_sample(fb))


def stable(read, guard, *, expected=None, clock=time.monotonic):
    window = StartWindow()
    frames = set()
    start = last = clock()
    while True:
        fb = read()
        index, sg, row = guard.observe(fb)
        now = clock()
        require(now-start < 6 and now-last < MAX_POLL, '静止采样超时或间断')
        last = now
        if expected is None:
            expected = index
        require(index == expected, '等待时刚度变化')
        frames.add(sg)
        if window.add(*row) and len(frames) >= 3 and now-start >= .8:
            return fb, index, sorted(frames)


def ramp(read, write_k, held, log, guard, start, goal, *, clock=time.monotonic):
    """One outstanding command at most. No retries or automatic rollback."""
    require(goal in (0, FULL) and guard.last[2] == start, '刚度起点或目标无效')
    current = start
    last = clock()

    def sample():
        nonlocal last
        fb = read()
        i, sg, row = guard.observe(fb)
        held()
        now = clock()
        require(now-last < MAX_POLL, '监视循环间断')
        last = now
        return i, sg, row

    while current != goal:
        index, before, _ = sample()
        require(index == current, '写入前刚度改变')
        nxt = next_profile(current, goal, guard.joint_error, firm=guard.firm)
        if guard.firm:
            k, d = FIRM_PROFILES[nxt]
            check_firm_range(k, d)
            args = (k.copy(), d.copy())
        else:
            args = (PROFILES[nxt].copy(),)
        log('request', nxt)
        require(clock()-last < .04, '写入前反馈已过期')
        held()
        require(write_k(*args) == 0, 'SDK 写入关节参数失败')
        sent = last
        acknowledged = False
        while True:
            index, sg, _ = sample()
            require(last-sent < ACK_TIMEOUT, f'刚度 {nxt}% SG 回读超时')
            require(index == nxt or (not acknowledged and index == current), '出现未请求的刚度')
            if index == nxt and sg > before and last-sent >= .25:
                break
            acknowledged = index == nxt
        current = nxt
        log('confirmed', current)

    # Keep monitoring at the endpoint across two further SG updates.
    end = last
    frames = set()
    window = StartWindow()
    while True:
        index, sg, row = sample()
        require(index == goal, '终点刚度回读不符')
        require(last-end < 6, '终点稳定复核超时')
        frames.add(sg)
        if window.add(*row) and len(frames) >= 3 and last-end >= 1.:
            log('verified', goal)
            return
