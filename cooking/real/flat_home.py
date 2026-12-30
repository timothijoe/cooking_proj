"""B arm local return or one horizontal out-and-back. The hand is read-only."""
import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import json
import signal
import subprocess
import time

import numpy as np

from . import wuji_air as hand, wuji_pair as pair
from . import arm_response
from .arm_tracking import (MAX_FRAME_S, RESUME_MM, LEAD_MM, FOLLOW_LEAD_MM, FOLLOW_SPEED,
                           ReferencePath, StartWindow)
from .distance_jog import array
from .gamepad import wait_receiver_match
from .gamepad_control import Mapping
from .gamepad_home import pose_delta
from .hand_clearance import MIN_HEIGHT_MM, check_sweep, pad_heights
from .level_only import FeedbackReader
from .linux_gamepad import LinuxGamepad
from .poses import right_standard
from .poses.cplus import CPLUS_RAD
from .receiver_preflight import inspect_receiver
from .resources import recording, require_hardware
from .sdk_action import rotvec_to_sdk_abc
from .wuji_air import RB, require
from .wuji_mount import palm_rotation

LB = 310
REF = right_standard()
HOME = np.array(REF['tcp_pose'])
JOINTS = np.array(REF['q_deg'])
TOL_MM, TOL_DEG = .75, .15
MAX_MM, MAX_DEG, MAX_Y = 15., 2., 4.
RATE = 10.
ZERO = [0.]*6
RETREAT_MM = 5.
ROUND_TRIP_TOL_MM = .25


def error(p, goal=HOME):
    # pose_delta preserves the position units of its arguments (SDK mm here).
    delta = pose_delta(p, goal)
    return delta, np.linalg.norm(delta[:3]), np.degrees(np.linalg.norm(delta[3:]))


def arrived(p):
    _, mm, deg = error(p)
    return mm <= TOL_MM and deg <= TOL_DEG


def report(p):
    d, mm, deg = error(p)
    return (f'目标减实测 XYZ {d[:3].round(3).tolist()} mm，'
            f'位置差 {mm:.3f} mm，朝向差 {deg:.3f}°')


def validate(fb, previous, now_ns, *, radius=100.):
    require(fb.get('schema') == 'omi-sdk04-feedback-v1' and not fb.get('walk_tag'),
            '反馈格式不符或有其他步进任务')
    require(fb['rt_frame'] > previous and 0 <= now_ns-fb['host_ns'] < 80_000_000,
            '右臂反馈过期或帧号未递增')
    actual, reference = pair.pose(fb)
    require(fb['envelope_radius_mm'] == radius, '工作空间限制不符')
    anchor = array(fb['envelope_anchor_mm'], (3,))
    for p in (actual, reference, HOME):
        require(np.linalg.norm(p[:3,3]-anchor) < .9*radius, '靠近工作空间边界')
    offset = pose_delta(actual, reference)
    require(np.linalg.norm(offset[:3]) < 4. and np.linalg.norm(offset[3:]) < np.deg2rad(1.),
            '右臂实际与控制参考偏差过大')
    q = array(fb['q_deg'], (7,))
    qref = array(fb['reference_joint_deg'], (7,))
    require(np.max(abs(q-JOINTS)) < 6. and np.max(abs(qref-q)) < 1.,
            '右臂关节不在局部回位范围')
    require(fb['jacobian_rows']=='v_m_per_rad,w_rad_per_rad' and
            np.linalg.cond(array(fb['jacobian'],(6,7))) < 40., '局部雅可比异常')
    d,mm,deg=error(actual)
    require(mm <= MAX_MM and abs(d[1]) <= MAX_Y and deg <= MAX_DEG,
            '超出局部回位范围。'+report(actual))
    return actual


def retreat_goal(start):
    require(arrived(start), '往返须从平掌悬停 01 容差内开始。'+report(start))
    goal = start.copy()
    goal[2,3] += RETREAT_MM  # +Z in the B-arm SDK base, as in the C+ walk.
    return goal


@dataclass(frozen=True)
class SingleMove:
    """A one-way wrist retreat, or a relaxed return to the saved full pose."""
    back_mm: float | None = None

    def __post_init__(self):
        if self.back_mm is not None and not 1. <= self.back_mm <= 10.:
            raise ValueError('单次退腕距离须为 1 至 10 mm')

    @property
    def tolerance(self):
        return 3. if self.back_mm is None else min(1., .2*self.back_mm)

    @property
    def label(self):
        return ('回平掌悬停 01' if self.back_mm is None else
                f'沿手腕自身后方退 {self.back_mm:g} mm，单程')

    def satisfied(self, p):
        _, mm, deg = error(p)
        return self.back_mm is None and mm <= self.tolerance and deg <= TOL_DEG

    def goal(self, p, fb):
        goal = HOME.copy()
        if self.back_mm is not None:
            # In the mounted hand, distal is -Z. Lock +Z at the trigger, including tilt.
            goal = p.copy()
            goal[:3,3] += self.back_mm*palm_rotation(p[:3,:3])[:,2]
        delta, mm, angle = error(goal)
        require(mm <= MAX_MM and abs(delta[1]) <= MAX_Y and angle <= MAX_DEG,
                '目标超出平掌悬停 01 局部范围，请缩短行程')
        anchor = array(fb['envelope_anchor_mm'], (3,))
        ref = array(fb['reference_tcp_pose'], (4,4))
        for end in (goal[:3,3], goal[:3,3]+ref[:3,3]-p[:3,3]):
            require(np.linalg.norm(end-anchor) < .9*pair.RADIUS, '目标靠近接收端工作空间边界')
        return goal

    def progress(self, start, p, goal):
        _, mm, deg = error(p, goal)
        prefix = ''
        if self.back_mm is not None:
            axis = palm_rotation(start[:3,:3])[:,2]
            distance = float((p[:3,3]-start[:3,3]) @ axis)
            prefix = f'沿腕轴实退 {distance:.3f}/{self.back_mm:g} mm，'
        return f'{prefix}三维位置差 {mm:.3f} mm，朝向差 {deg:.3f}°'


class RetreatTrace:
    """Pair actual and receiver reference FK from each validated frame, no disk I/O in motion."""
    def __init__(self, *, retreat=True):
        self.rows = []
        self.prefix = 'retreat5' if retreat else 'flat_home'

    def observe(self, fb):
        self.rows.append({k:fb.get(k) for k in (
            'host_ns', 'rt_frame', 'tcp_pose', 'reference_tcp_pose', 'q_deg',
            'reference_joint_deg', 'controller_cmd_deg', 'servo_cmd_deg', 'ext_torque',
            'controller_tool', 'controller_state', 'jacobian', 'jacobian_rows',
            'sensor_torque', 'gravity_torque', 'qd', 'comp_offset_deg')})

    def summary(self):
        if self.prefix in ('wrist_back', 'home_near'):
            row = self.rows[0]
            goal = np.asarray(row['goal'])
            start = np.asarray(row['tcp_pose'])
            current = np.asarray(self.rows[-1]['tcp_pose'])
            progress = SingleMove(row['back_mm']).progress(start, current, goal)
            ref = self.rows[-1].get('reference_tcp_pose')
            if self.prefix == 'wrist_back' and ref is not None:
                gap = (np.asarray(ref)[:3,3]-current[:3,3]) @ -start[:3,2]
                progress += f'，沿退腕方向参考减实测 {gap:+.3f} mm'
            return progress
        def z(row, field):
            return float(row[field][2][3])
        first, last = self.rows[0], self.rows[-1]
        actual = z(last,'tcp_pose')
        ref = z(last,'reference_tcp_pose')
        lag = last.get('added_lag_mm')
        detail = '' if lag is None else f'，新增三维偏差 {lag:.3f} mm'
        return (f"实测 ΔZ {actual-z(first,'tcp_pose'):+.3f} mm，"
                f"参考 ΔZ {ref-z(first,'reference_tcp_pose'):+.3f} mm，"
                f"参考减实测 Z {ref-actual:+.3f} mm{detail}")

    def response_report(self):
        if self.prefix in ('wrist_back', 'home_near'):
            # A base-Z-only decomposition would misreport the tilted wrist axis.
            return
        # Retain the last zero of the first leg as the return baseline.
        split = next((i for i,r in enumerate(self.rows)
                      if i and r.get('phase')=='home'), len(self.rows))
        legs = [('回位',self.rows)] if self.prefix == 'flat_home' else [
            ('退腕',self.rows[:split]), ('回程',self.rows[split-1:])]
        for label, rows in legs:
            if len(rows) < 2 or rows[0].get('controller_cmd_deg') is None:
                continue
            try:
                print(f'{label}诊断，'+arm_response.summary(arm_response.response(rows)),flush=True)
            except (TypeError, ValueError, KeyError, IndexError) as exc:
                print(f'{label}诊断数据不足，{exc}',flush=True)

    def save(self):
        if self.rows:
            print('最后有效反馈，'+self.summary(), flush=True)
            try:
                path = recording(f"{self.prefix}_{self.rows[0]['host_ns']}.json")
                path.write_text(json.dumps(self.rows, ensure_ascii=False))
                print(f'反馈记录已保存到 {path}', flush=True)
            except (OSError, TypeError, ValueError) as exc:
                print(f'反馈记录保存失败 {exc}', flush=True)
            self.response_report()


JOINT_LIMITS_DEG = np.array([.15,.20,.15,.15,.15,.15,.15])


class StaticStart:
    """Bind a stationary, impedance-checked window to the specific trigger frame."""
    def __init__(self, origin, ref_origin):
        self.origin = origin.copy()
        self.ref_origin = ref_origin.copy()
        self.window = StartWindow()
        self.first_ns = self.last_ns = self.frame = None
        self.kd = self.last = None
        self.ready = False

    @staticmethod
    def settings(fb):
        tool = fb['controller_tool']
        return array([tool['joint_k'],tool['joint_d']], (2,7))

    def add(self, fb):
        self.ready = False
        mats = pair.pose(fb)
        stationary(mats[0], self.origin)
        stationary(mats[1], self.ref_origin)
        bias = pair.start_sample(mats,fb)
        stamp, frame = fb['host_ns'],fb['rt_frame']
        if self.last_ns is None:
            self.first_ns = stamp
            self.kd = self.settings(fb)
        else:
            require(frame > self.frame and 0 < stamp-self.last_ns < MAX_FRAME_S*1e9,
                    '起步采样不连续，请重新检查')
            require(np.array_equal(self.kd,self.settings(fb)), '等待时刚度或阻尼变化')
        self.last_ns, self.frame = stamp, frame
        self.last = mats.copy()
        stable = self.window.add(*mats, bias, pair.j2_sample(fb))
        self.ready = stable and stamp-self.first_ns >= 350_000_000
        return self.ready

    def matches(self, p, ref):
        return self.ready and np.array_equal(self.last, [p,ref])

    def check_tracking(self, fb, p, ref):
        require(fb is not None and fb['rt_frame'] > self.frame and fb['host_ns'] > self.last_ns,
                '缺少静态起点之后的新反馈')
        mats = pair.pose(fb)
        require(np.array_equal(mats,[p,ref]), '关节与法兰反馈不同步')
        require(np.array_equal(self.kd,self.settings(fb)), '运动中刚度或阻尼变化')
        # Continue the original joint bounds during this loaded start. A second
        # trigger cannot reset the absolute joint errors or the K/D settings.
        pair.start_sample(mats,fb)
        self.ready = False
        self.frame, self.last_ns = fb['rt_frame'],fb['host_ns']

    @staticmethod
    def limit(fb, v, w):
        # Estimate joint rates in degrees/s. Reserve the receiver hold interval
        # and one maximum-age sample even if the actual joints stop moving.
        jac = array(fb['jacobian'],(6,7))
        # Do not rely on translation and rotation canceling one another.
        components = np.zeros((6,2))
        components[:3,0], components[3:,1] = v/1000.,w
        rates = np.degrees(np.linalg.lstsq(jac,components,rcond=None)[0])
        q = array(fb['q_deg'],(7,))
        limits = JOINT_LIMITS_DEG
        scale = 1.
        for field in ('controller_cmd_deg','reference_joint_deg'):
            error_deg = array(fb[field],(7,))-q
            for sign in (-1.,1.):
                rate = np.maximum(sign*rates,0.).sum(axis=1)
                active = rate > 1e-10
                if active.any():
                    # Reserve the existing reference-to-echo tolerance.
                    margin = limits - .005 - sign*error_deg
                    scale = min(scale,float(np.min(margin[active]/(rate[active]*(.25+.08)))))
        return v*max(0.,scale),w*max(0.,scale)


def preview(fb, fingers, *, retreat=False, window=None, quiet=False, move=None):
    def show(*args, **kwargs):
        if not quiet:
            print(*args, **kwargs)

    p = np.asarray(fb['tcp_pose'])
    goal = move.goal(p, fb) if move else (retreat_goal(p) if retreat else HOME)
    delta, _, deg = error(p, goal)
    jac = array(fb['jacobian'], (6,7))
    ref = np.asarray(fb['reference_tcp_pose'])
    if move:
        show(f'{move.label}，三维位置容差 {move.tolerance:g} mm，朝向容差 {TOL_DEG:g}°。')
        if move.back_mm:
            show(f'起步参考限值 {LEAD_MM:g} mm，确认实退且关节有余量时最多 {FOLLOW_LEAD_MM:g} mm。')
        show(f'预计基座 ΔXYZ {delta[:3].round(3).tolist()} mm，目标 XYZ {goal[:3,3].round(3).tolist()} mm。')
        if move.satisfied(p):
            return True
    else:
        show(report(p), flush=True)
    show(f'接收端参考减实测 XYZ {(ref[:3,3]-p[:3,3]).round(3).tolist()} mm。', flush=True)
    if move or retreat or not arrived(p):
        path = ReferencePath(p, ref, goal, window=window)
        if move and move.back_mm:
            show(f'沿退腕方向参考减实测 {path.lead:+.3f} mm，负值表示参考落后。')
        if path.static_window is not None:
            show(f'静态起点已复核，沿目标方向领先 {path.lead:.3f} mm。'
                  '保留关节偏差限制，运动新增偏差按双键触发帧计算。', flush=True)
    legs = [delta]
    if retreat:
        show(f'当前法兰 Z 实测 {p[2,3]:.3f} mm，接收端参考 {ref[2,3]:.3f} mm，'
              f'参考减实测 {ref[2,3]-p[2,3]:+.3f} mm。')
        anchor = array(fb['envelope_anchor_mm'], (3,))
        require(np.linalg.norm(goal[:3,3]-anchor) < 90., '退腕目标靠近工作空间边界')
        legs = [pose_delta(p, goal), pose_delta(goal, HOME)]
        show(f'右臂 B 单次往返。实测起点 {p[:3,3].round(3).tolist()} mm，'
              f'沿 SDK +Z 水平后退 5 mm 至 {goal[:3,3].round(3).tolist()} mm，'
              f'复核后自动回平掌悬停 01 {HOME[:3,3].round(3).tolist()} mm。')
    peak = max(np.degrees(abs(np.linalg.lstsq(
        jac, np.r_[d[:3]/1000,d[3:]], rcond=None)[0])).max() for d in legs)
    require(peak < 5., '局部估算关节变化过大')
    # The hand does not articulate. Use the existing mesh check and budget
    # the vertical travel, lateral tracking error and rotation of a 300 mm radius.
    _, height = check_sweep(np.tile(fingers,(3,101,1)),p[:3,:3])
    clearance = height - abs(delta[1]) - 300.*np.radians(deg+.5) - 2.
    if move:
        clearance -= max(0., HOME[1,3]-2.-p[1,3])
    require(clearance >= MIN_HEIGHT_MM, '模型估算手部回位净空不足')
    show(f'局部线性估算最大关节变化 {peak:.2f}°，模型净空估算 {clearance:.1f} mm。'
          '仅模型筛查，未检查现场障碍物。',flush=True)
    if move:
        return False
    shapes = [('当前失能手型', fingers)]
    if not retreat:
        shapes.append(('C+ 目标', CPLUS_RAD))
    for label,q in shapes:
        z = pad_heights(q,p)
        show(f'{label}指腹最低点相对模型海绵平面（食、中、无名）{z.round(2).tolist()} mm，'
              f'食指相对中指 {z[0]-z[1]:+.2f} mm。')
    if retreat:
        show('只读监视手指，不发送手指动作。两键保持完成往返，松开任一键中止，不自动回位。')
    return not retreat and arrived(p)


class Return:
    """One monitored hold, at most 1 mm/s and 0.25 deg/s, no automatic retry."""
    def __init__(self, start, now, *, goal=HOME, precision=False, reference=None, baseline=None, window=None, move=None):
        self.feedback_required = reference is not None
        self.path = ReferencePath(start, start if reference is None else reference,
                                  goal, baseline=baseline, window=window)
        self.verified_since = None
        self.start = start.copy()
        self.goal = goal.copy()
        self.tol = np.array([ROUND_TRIP_TOL_MM,.07] if precision else [TOL_MM,TOL_DEG])
        self.settle = np.array([.25,.12]) if precision else self.tol
        self.move = move
        self.rest_pose = None
        self.near_history = []
        self.travel_history = [(now, 0.)]
        self.waiting_since = None
        self.resume_frames = 0
        if move:
            # Aim inside the acceptance region. Do not keep driving a stalled wrist there.
            self.tol = np.array([min(.2, move.tolerance*.6) if move.back_mm else TOL_MM, TOL_DEG])
            self.settle = np.array([move.tolerance, TOL_DEG])
        # Keep the original progress watchdog independent of arrival tolerance.
        self.progress_step = .04 if precision else .1
        self.last = self.begin = now
        self.stop = None
        self.done = False
        self.budget = np.zeros(2)
        self.initial = np.array(error(start, goal)[1:])
        # A loaded start may be strongly speed limited. Allow additional time
        # only for relaxed home, still subject to the independent 2 s progress test.
        self.timeout = 25.
        if move and move.back_mm is None:
            self.timeout = min(120., max(25., 8.+self.initial[0]/.1))
        self.best = self.initial.copy()
        self.history = [(now,start[1,3])]
        self.progress = self.position_progress = now
        self.position_best = self.initial[0]
        self.score = self.progress_score(*self.initial)

    def progress_score(self, mm, deg):
        # An acceptable angular residual must not cancel genuine linear travel.
        if self.move:
            deg = max(0., deg-self.tol[1])
        return mm+deg/.25

    def following_wrist(self, p, now, fb):
        """Grant extra lead only on recent measured progress in the commanded direction."""
        if not (self.move and self.move.back_mm and self.feedback_required and fb is not None):
            return False
        direction = self.path.direction
        travel = float((p[:3,3]-self.start[:3,3]) @ direction)
        history = self.travel_history
        history.append((now,travel))
        while len(history) > 1 and now-history[1][0] >= .4:
            history.pop(0)
        if (self.waiting_since is not None or self.path.paused is not None or self.stop is not None
                or len(history) < 4 or now-history[0][0] < .4 or travel < .1
                or travel-history[0][1] < .1 or travel-history[-3][1] < .02
                or travel-history[-2][1] < .005):
            return False
        if any(fb.get(key) is None for key in
               ('q_deg','controller_cmd_deg','reference_joint_deg','jacobian')):
            return False
        q = array(fb['q_deg'], (7,))
        cmd = array(fb['controller_cmd_deg'], (7,))
        ref = array(fb['reference_joint_deg'], (7,))
        if (np.max(abs(cmd-ref)) >= .005 or
                np.any(np.maximum(abs(q-cmd),abs(q-ref)) >= JOINT_LIMITS_DEG-.005)):
            return False
        safe_v, _ = StaticStart.limit(fb, FOLLOW_SPEED*direction, np.zeros(3))
        return bool(np.linalg.norm(safe_v) >= FOLLOW_SPEED-1.e-8)

    def wait_for_following(self, now, mm):
        """Only monitor when the lead limiter has stopped an acknowledged motion.

        Keep the original baseline, pending commands, distance budget, and all
        trajectory checks. Never resume just because a timer elapsed.
        """
        if self.waiting_since is None:
            if (self.path.headroom > 0 or self.path.lag <= RESUME_MM or
                    self.path.distance < self.progress_step or mm <= self.tol[0]):
                return False
            self.waiting_since = now
            self.waiting_mm = mm
            self.path.speed = 0.
            print(f'跟踪余量用完，参考推进 {self.path.distance:.3f} mm，'
                  f'新增偏差 {self.path.lag:.3f} mm。只发零增量，最多等 2 秒。'
                  '保持双键且实测追上后低速继续，松键结束。',flush=True)
        if now-self.waiting_since >= 2.:
            raise RuntimeError(f'等候 2 秒后仍未满足继续条件，本次未完成。'
                               f'参考推进 {self.path.distance:.3f} mm，实测沿目标方向'
                               f'{self.measured_mm:+.3f} mm，剩余 {mm:.3f} mm，'
                               f'新增偏差 {self.path.lag:.3f} mm。请松键检查，不自动重试')
        recovered = (self.path.paused is None and self.path.lag <= RESUME_MM and
                     self.path.headroom > 0 and mm < self.waiting_mm-self.progress_step and
                     mm < self.position_best-self.progress_step)
        self.resume_frames = self.resume_frames+1 if recovered else 0
        if self.resume_frames < 3:
            return True
        self.waiting_since = None
        self.resume_frames = 0
        self.path.ramp = None
        print(f'连续 3 帧确认实测追上，新增偏差 {self.path.lag:.3f} mm，重新核对推进条件。',flush=True)
        return False

    def tick(self, p, now, *, reference=None, feedback=None):
        require(0 <= now-self.last < MAX_FRAME_S, '回位反馈超时')
        require(now-self.begin < self.timeout,
                f'右臂总用时超时，实测剩余位置差 {error(p,self.goal)[1]:.3f} mm')
        self.last = now
        require(reference is not None or not self.feedback_required, '缺少接收端参考反馈')
        if self.path.static_window is not None:
            self.path.static_window.check_tracking(feedback,p,reference)
        was_paused = self.path.paused is not None
        self.path.observe(p, p if reference is None else reference, now,
                          following=self.following_wrist(p, now, feedback))
        if self.waiting_since is None and was_paused != (self.path.paused is not None):
            state = '暂停推进' if not was_paused else '恢复低速推进'
            print(f'{state}，新增跟踪偏差 {self.path.lag:.3f} mm。', flush=True)
        delta, mm, deg = error(p, self.goal)
        e = np.array([mm,deg])
        self.best = np.minimum(self.best,e)
        require(np.all(e-self.best < [1.,.35]), '与目标的偏差反向增大')
        require(self.start[1,3]-p[1,3] < 4., '累计下降达到 4 mm')
        self.history = [(t,y) for t,y in self.history if now-t <= .6]
        self.history.append((now,p[1,3]))
        require(max(y for _,y in self.history)-p[1,3] < 1., '法兰快速下降')
        axis = self.goal[:3,3]-self.start[:3,3]
        travel = p[:3,3]-self.start[:3,3]
        self.measured_mm = float(travel @ self.path.direction)
        fraction = np.clip(travel@axis/max(axis@axis,1e-12),0.,1.)
        require(np.linalg.norm(travel-fraction*axis)<1.5,'偏离预定直线')
        accept = False
        if self.move:
            if self.move.back_mm:
                require(deg < .35, '退腕朝向变化过大')
            # An early stop is allowed only on measured arrival, not on sent distance.
            if np.all(e <= self.settle):
                self.near_history.append((now,mm))
                while len(self.near_history) > 1 and now-self.near_history[1][0] >= .6:
                    self.near_history.pop(0)
                then, previous_mm = self.near_history[0]
                accept = (self.path.distance >= self.path.length or self.path.lag >= .18
                          or (now-then >= .6 and previous_mm-mm < .05))
            else:
                self.near_history.clear()
        if np.all(e <= self.tol) or accept or self.stop is not None:
            if self.stop is None:
                self.stop = now
                self.waiting_since = None
            require(np.all(e <= self.settle), "停止后复核超差，不自动重试")
            if self.move:
                require(now-self.stop < 2., '进入位置容差后未能确认停稳')
                if self.rest_pose is None or np.any(np.array(error(p,self.rest_pose)[1:]) > [.1,.03]):
                    self.rest_pose = p.copy()
                    self.verified_since = None
            if self.path.lag > .25 or self.path.paused is not None:
                self.verified_since = None
                require(now-self.stop < 2., '到位后新增跟踪偏差未收敛')
            elif self.verified_since is None:
                self.verified_since = now
            elif now-self.verified_since >= .6:
                self.done = True
            return ZERO
        if self.move and self.wait_for_following(now, mm):
            return ZERO
        # Attitude convergence must not hide a stalled translation.
        if mm <= self.tol[0] or mm < self.position_best-self.progress_step:
            self.position_progress, self.position_best = now, mm
        if now-self.position_progress >= 2.:
            detail = ''
            if self.path.static_window is not None:
                j2 = pair.j2_sample(feedback)[2]
                detail = f'，J2 目标减实测 {j2:+.5f}°，限速预留后边界 ±0.195°'
            raise RuntimeError(f'平移没有持续接近目标，2 秒内未缩短 {self.progress_step:g} mm，'
                               f'位置差 {mm:.4f} mm，新增跟踪偏差 {self.path.lag:.3f} mm'+detail)
        score = self.progress_score(mm,deg)
        if score < self.score-self.progress_step:
            self.progress, self.score = now, score
        require(now-self.progress < 2.,
                f'没有持续接近目标，位置差 {mm:.4f} mm、朝向差 {deg:.4f}°，'
                f'停止判据为 {self.tol[0]:g} mm、{self.tol[1]:g}°')
        v, w = self.path.velocity(delta, self.tol, now)
        if self.move and self.move.back_mm:
            w = np.zeros(3)
        if self.path.static_window is not None:
            v,w = self.path.static_window.limit(feedback,v,w)
        self.path.sent += np.linalg.norm(v)/RATE
        self.budget += np.array([np.linalg.norm(v),np.degrees(np.linalg.norm(w))])/RATE
        require(np.all(self.budget < self.initial+[1.,.35]), '回位累计指令达到限制')
        return np.r_[v/RATE,rotvec_to_sdk_abc(w/RATE)].tolist()


class RoundTrip:
    """One RB+LB hold. Anchor the outbound goal exactly once, at the press."""
    def __init__(self, start, now, *, reference=None, window=None):
        self.start = start.copy()
        self.begin = now
        self.leg = Return(start, now, goal=retreat_goal(start), precision=True, reference=reference, window=window)
        self.outbound = True
        self.done = False
        self.last_log = now
        self.peak = 0.
        self.trace = None
        print('开始沿基座 +Z 退腕，保持 RB + LB。', flush=True)

    def tick(self, p, now, *, reference=None, feedback=None):
        require(now-self.begin < 30., '往返超时')
        travel, _, angle = error(self.start, p)
        z = travel[2]
        require(-1. < z < RETREAT_MM+.4, '退腕方向反向或超程')
        require(np.linalg.norm(travel[:2]) < 1. and angle < .35,
                '往返偏离水平路径或朝向变化过大')
        self.peak = max(self.peak, z)
        try:
            command = self.leg.tick(p, now, reference=reference, feedback=feedback)
        except RuntimeError as exc:
            phase = '退腕中止，未进入回程' if self.outbound else '回程中止'
            raise RuntimeError(f'{phase}，实测退距 {z:.3f} mm。{exc}') from exc
        if now-self.last_log >= 1.:
            self.last_log = now
            label = '退腕' if self.outbound else '回位'
            progress = self.trace.summary() if self.trace else f'相对起点 ΔZ {z:+.3f} mm'
            print(f'{label}中，{progress}，ΔY {travel[1]:+.3f} mm。', flush=True)
        if self.leg.done:
            if self.outbound:
                self.outbound = False
                self.leg = Return(p, now, precision=True, reference=reference,
                                  baseline=self.leg.path.baseline)
                print(f'退腕复核 {z:.3f} mm，保持两键，开始回平掌悬停 01。', flush=True)
            else:
                self.done = True
                print(f'单次往返完成，最大退距 {self.peak:.3f} mm。', flush=True)
        return command


def run(sample, pad, send, ok, *, origin, retreat=False, trace=None,
        clock=time.monotonic, sleep=time.sleep, window=None, move=None):
    phase = 'reset'
    task = None
    deadline = clock()+30.
    moving = False
    print('全部松键并回中，等提示。',flush=True)
    try:
        while ok():
            now = clock()
            p = sample()
            reference = array(sample.feedback['reference_tcp_pose'], (4,4))
            if trace is not None and task is not None:
                trace.observe(sample.feedback)
            held, down = hand.controls(pad)
            require({RB,LB} <= set(pad.button_map), '手柄缺少 RB 或 LB')
            centered = (not Mapping().action(pad.axes).any() and
                        all(pad.axes.get(i,-1.)<-.8 for i in (2,5)))
            if task is None:
                stationary(p, origin)
                if window is not None:
                    require(window.add(sample.feedback), '起步复核未完成')
                if move:
                    if move.satisfied(p):
                        print('回位已在容差内，未发送指令。')
                        return
                elif retreat:
                    retreat_goal(p)
                elif arrived(p):
                    print("已在容差内，未发送指令。")
                    return
                require(clock()<deadline, '等待回位按键超时')
                if not centered:
                    if phase != 'reset':
                        print('摇杆或扳机偏移，全部松键回中，等再次就绪。', flush=True)
                    phase = 'reset'
                elif not (held or down) and phase=='reset':
                    phase = 'ready'
                    print('就绪，先单独按住 RB。',flush=True)
                elif phase=='ready' and held==down=={RB} and not pad.rb_released:
                    phase='armed'
                    print('保持 RB，再按住 LB。全程保持两键，松开任一键请求停止。',flush=True)
                elif phase=='armed' and held=={RB,LB} and down=={LB} and not pad.rb_released:
                    require(not any(k==LB and not v and not init for k,v,init in pad.button_events),
                            'LB 被松开再按下')
                    if move:
                        goal = move.goal(p, sample.feedback)
                        task = Return(p, clock(), goal=goal, reference=reference, window=window, move=move)
                        print(f'{move.label}，锁定目标 {goal[:3,3].round(3).tolist()} mm。')
                    else:
                        task=(RoundTrip if retreat else Return)(p, clock(), reference=reference, window=window)
                    if trace is not None:
                        trace.observe(sample.feedback)
                        if move:
                            trace.prefix = 'wrist_back' if move.back_mm else 'home_near'
                            trace.rows[-1].update(goal=goal.tolist(), back_mm=move.back_mm,
                                                  tolerance_mm=move.tolerance)
                        path = task.leg.path if retreat else task.path
                        trace.rows[-1].update(static_gap_mm=path.offset.tolist(),
                                              static_lead_mm=path.lead,
                                              guarded_start=path.static_window is not None)
                        if retreat:
                            task.trace = trace
                        else:
                            last_report = clock()
                    moving=True
                    send(ZERO)  # Explicitly select BASE with a neutral command.
                elif phase!='reset' and (down or held != ({RB} if phase=='armed' else set())):
                    raise RuntimeError('按键顺序错误或松键')
            else:
                require(centered and held=={RB,LB} and not down and not pad.rb_released,
                        '回位按键松开或有其他输入')
                leg = task.leg if retreat else task
                if trace is not None:
                    trace.rows[-1]['phase'] = 'out' if ((retreat and task.outbound) or
                                                           (move and move.back_mm)) else 'home'
                try:
                    command = task.tick(p, clock(), reference=reference, feedback=sample.feedback)
                finally:
                    if trace is not None:
                        trace.rows[-1].update(added_lag_mm=float(leg.path.lag),
                                              paused=leg.path.paused is not None,
                                              waiting_for_feedback=leg.waiting_since is not None,
                                              reference_progress_mm=float(leg.path.distance),
                                              lead_limit_mm=leg.path.lead_limit,
                                              headroom_mm=float(leg.path.headroom) if hasattr(leg.path,'room') else None)
                if trace is not None:
                    trace.rows[-1]['requested'] = command
                send(command)
                if not retreat and trace is not None and clock()-last_report >= 1.:
                    last_report = clock()
                    if move:
                        print(f'{trace.summary()}，参考推进 {task.path.distance:.3f} mm，'
                              f'新增偏差 {task.path.lag:.3f} mm，当前推进限值 {task.path.lead_limit:g} mm。', flush=True)
                    else:
                        print('回位中，'+trace.summary()+'。'+report(p), flush=True)
                if task.done:
                    moving=False
                    status = move.progress(task.start,p,task.goal) if move else report(p)
                    print('已请求停止并复核到位。请松开 LB、RB。'+status,flush=True)
                    return
            sleep(max(0.,1./RATE-(clock()-now)))
        raise RuntimeError('ROS 已关闭')
    finally:
        if moving and ok():
            send(ZERO)


def stationary(p, origin):
    delta = pose_delta(origin, p)
    require(np.linalg.norm(delta[:3]) < .3 and np.linalg.norm(delta[3:]) < np.deg2rad(.08),
            '等待时右臂移动，退出重新检查')


def main():
    parser = argparse.ArgumentParser(description='平掌悬停 01，默认只读检查')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--return-arm', action='store_true')
    mode.add_argument('--check-retreat', action='store_true')
    mode.add_argument('--trial-retreat', action='store_true')
    mode.add_argument('--wrist-back', type=float, metavar='MM')
    mode.add_argument('--check-wrist-back', type=float, metavar='MM')
    mode.add_argument('--near', action='store_true')
    mode.add_argument('--check-near', action='store_true')
    args = parser.parse_args()
    move = None
    if args.near or args.check_near:
        move = SingleMove()
    elif args.wrist_back is not None or args.check_wrist_back is not None:
        move = SingleMove(args.wrist_back if args.wrist_back is not None else args.check_wrist_back)
    limits = (pair.RADIUS,.12) if move else (100.,.25)
    retreat = args.check_retreat or args.trial_retreat
    live = args.return_arm or args.trial_retreat or args.near or args.wrist_back is not None
    require_hardware()
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String, Float64MultiArray, MultiArrayDimension

    signal.signal(signal.SIGTERM, signal.default_int_handler)
    with ExitStack() as stack:
        ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(ros.shutdown)
        node = ros.create_node('flat_hover_return', enable_rosout=False, start_parameter_services=False)
        stack.callback(node.destroy_node)
        inspect_receiver(pair.TOPIC, require_connected=True, expected_manual_rate=RATE,
                         expected_limits=limits, existing_node=node)
        reader = FeedbackReader()
        node.create_subscription(String, pair.FB, reader.receive, 1)
        hand.w.set_log_level('warn')
        _, states, diag = pair.open_right_hand(stack, observe_only=True)
        fingers = hand.position(states)
        pub = None
        previous = -1
        fb = None

        def sample(timeout=.05):
            nonlocal previous, fb
            require(all(j.status_word.ext_state == 1 for j in hand.latest(diag, timeout=.04)),
                    '右手未保持失能')
            require(np.max(abs(hand.position(states)-fingers)) < .02, '右手手型发生变化')
            deadline = time.monotonic()+timeout
            while True:
                _, fb = reader.read(lambda t: ros.spin_once(node, timeout_sec=t),
                                    timeout=deadline-time.monotonic())
                if fb['rt_frame'] != previous:
                    break
            require(node.count_publishers(pair.FB) == 1 and not node.count_publishers(pair.POLICY)
                    and node.count_publishers(pair.TOPIC) == int(pub is not None)
                    and (pub is None or pub.get_subscription_count() == 1), '反馈或控制通道冲突')
            p = validate(fb, previous, time.time_ns(), radius=limits[0])
            previous = fb['rt_frame']
            sample.feedback = fb
            return p

        origin = sample(4.)
        reference_origin = pair.pose(fb)[1]

        def collect_window():
            window = StaticStart(origin, reference_origin)
            deadline = time.monotonic()+3.
            while not window.add(fb):
                require(time.monotonic()<deadline,'起步稳定性采样超时')
                sample()
            return window

        from .arm_k_ramp import settings, summary, FULL
        print(summary(fb['controller_tool']))
        if live:
            require(settings(fb['controller_tool']) in (0, FULL), '刚度切换未完成，暂不回位')
        window = collect_window()
        if preview(fb, fingers, retreat=retreat, window=window, move=move):
            print('平掌悬停 01 已在容差内，未创建运动发布端，未发送指令。')
            return
        if not live:
            print('仅只读预览，未发送指令。')
            return
        token = 'BACK5' if retreat else 'HOME'
        action = '沿 SDK +Z 退腕 5 mm 后自动回位' if retreat else '局部回位'
        if move:
            token = 'BACK' if move.back_mm else 'HOME'
            action = move.label
        require(input(f'仅右臂 B {action}。确认方向、双臂静止、右手悬空失能、全程净空、人员离开工作区、'
                      f'无其他控制程序且独立急停可用，输入 {token} 继续：').strip() == token, '取消')
        pair.network_check()
        pad = LinuxGamepad()
        stack.callback(pad.close)
        require(subprocess.run(['fuser', '-s', pad.path]).returncode == 1, '手柄已被占用')
        sample()
        require(np.array_equal(window.kd,StaticStart.settings(fb)), '确认期间刚度或阻尼变化')
        confirmation = collect_window()
        if preview(fb, fingers, retreat=retreat, window=confirmation, quiet=True, move=move):
            print('已到位，未发送指令。')
            return
        pub = node.create_publisher(Float64MultiArray, pair.TOPIC, 1)
        wait_receiver_match(ros, node, pub, pair.TOPIC)
        # Never reuse a preflight window across a blocking prompt, mesh check
        # or discovery wait. No commands until an entirely fresh window passes.
        sample()
        prior_kd = window.kd
        window = collect_window()
        require(np.array_equal(prior_kd,window.kd), '等待期间刚度或阻尼变化')

        def send(data):
            msg = Float64MultiArray(data=data)
            msg.layout.dim = [MultiArrayDimension(label='xbox:base', size=6, stride=6)]
            pub.publish(msg)

        trace = RetreatTrace(retreat=retreat)
        try:
            run(sample, pad, send, ros.ok, origin=origin, retreat=retreat, trace=trace,
                window=window, move=move)
        finally:
            trace.save()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, KeyError, OSError, EOFError, KeyboardInterrupt) as exc:
        raise SystemExit(f'右臂退出，请松键并核对右臂。{exc}') from None
