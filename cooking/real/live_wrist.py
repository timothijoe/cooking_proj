"""Continuous horizontal B-arm position jog. No device calls at import."""
import time

import numpy as np

from . import wuji_pair as pair
from .arm_response import feedback_snapshot
from .gamepad_control import ABS_RY, BTN_TR as RB
from .wuji_air import require
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import CM_SPEED, LIVE_RADIUS


class LiveStick:
    def __init__(self, mapping):
        self.mapping = mapping
        self.released = self.armed = False
        self.direction = 0
        self.need_center = False

    def poll(self, pad):
        require(pad.poll(), '手柄断开或读取失败 '+pad.error)
        action = self.mapping.action(pad.axes)
        keys = {key for key, down in pad.buttons.items() if down}
        events = [(key, down) for key, down, init in pad.button_events if not init]
        require(ABS_RY in pad.axes, '缺少右摇杆反馈')
        # RB must be engaged at neutral. Do not resume on a held deflection,
        # a queued release/repress, other controls, or a direct reversal.
        if (keys != {RB} or any(key != RB or not down for key,down in events)
                or action[1:].any() or any(pad.axes.get(i,-1.) >= -.8 for i in (2,5))):
            self.released = not keys and not action.any() and all(pad.axes.get(i,-1.) < -.8 for i in (2,5))
            self.armed = False
            self.direction = 0
            return 0.
        value = float(action[0])*self.mapping.hz*1000.
        if self.released:
            self.armed = not value
            self.released = False
        if not value:
            self.direction = 0
            self.need_center = False
        if value*self.direction < 0:
            self.need_center = True
        if not self.armed or self.need_center:
            return 0.
        self.direction = int(np.sign(value))
        return float(np.clip(value, -CM_SPEED, CM_SPEED))


def room(points, anchor, axis):
    """Distance to the fixed sphere along the requested ray, for both FK poses."""
    delta = points-anchor
    along = delta @ axis
    side = delta-np.outer(along, axis)
    return float(np.min(np.sqrt(np.maximum(0., LIVE_RADIUS**2-(side*side).sum(axis=1)))-along))


class LiveDrive:
    def __init__(self, poses, axis, anchor):
        self.axis = axis.copy()
        self.anchor = np.asarray(anchor, float).copy()
        self.base = poses.copy()
        self.sign = 0
        self.ready = True
        self.idle = poses.copy()
        self.settling = None
        self.stop_reason = None
        self.v = 0.

    def stop(self, now, reason):
        self.sign = 0
        self.ready = False
        self.settling = now
        self.rest = None
        self.stop_reason = reason
        self.v = 0.
        return 0.

    def update(self, now, requested, poses, fb):
        pos = poses[:, :3, 3]
        require(np.array_equal(self.anchor, fb['envelope_anchor_mm']), '接收端锚点发生变化')
        require(np.max(np.abs(pos[:,1]-self.anchor[1])) < .6, '连续移动高度变化达到 0.6 mm')
        require(np.linalg.norm(poses[:,:3,:3]-self.base[:,:3,:3], axis=(1,2)).max() < .012,
                '连续移动朝向变化过大')
        delta = pos-self.base[:,:3,3]
        require(np.linalg.norm(delta[1]-self.axis*(delta[1]@self.axis)) < .6, '参考偏离水平直线')
        gap = np.linalg.norm(pos[1]-pos[0])
        require(gap < .65, f'连续移动跟踪差 {gap:.3f} mm')
        if self.settling is not None:
            require(now-self.settling < 2., '停发后右腕未稳定，请检查现场')
            if gap >= .05:
                self.rest = None
            elif self.rest is None or np.linalg.norm(pos[0]-self.rest) > .03:
                self.rest, self.rest_time = pos[0].copy(), now
            elif now-self.settling >= .12 and now-self.rest_time >= .08:
                self.settling = None
                self.idle = poses.copy()
            return 0.
        if not self.sign:
            require(np.max(np.linalg.norm(pos-self.idle[:,:3,3],axis=1)) < .1, '等待期间右腕发生位移')
            if not requested:
                self.ready = True
                return 0.
            if not self.ready:
                return 0.
            self.bias = pair.start_sample(poses, fb, wrist_jog=True)
            self.sign = int(np.sign(requested))
            self.start = pos.copy()
            self.last = self.watch_time = now
            self.mark = self.issued = 0.
            self.v = .15
            self.stop_reason = None
        if self.sign*requested <= 0:
            return self.stop(now, '已停发')
        direction = self.sign*self.axis
        left = room(pos,self.anchor,direction)
        if left <= .05:
            return self.stop(now, '已到连续移动边界')
        actual, ref = (pos-self.start) @ direction
        require(actual > -.2 and ref > -.1, '右腕运动方向异常')
        added = pair.tracking(pair.controller_offset(fb), self.bias)
        require(added < .65, '新增跟踪偏差过大')
        dt = now-self.last
        require(0 <= dt < .06, '连续移动控制周期超时')
        self.issued += self.v*dt
        if actual-self.mark >= .03:
            self.mark, self.watch_time, self.issued = actual, now, 0.
        if now-self.watch_time >= 1. and self.issued >= .25:
            raise RuntimeError('右腕未持续跟随，已取消输入')
        echo = np.subtract(fb['controller_cmd_deg'], fb['reference_joint_deg'])
        following = actual >= .1 and np.max(abs(echo)) < .005 and now-self.watch_time < .25
        self.v = min(abs(requested), CM_SPEED if following else 1.,
                     self.v+50.*min(.025,dt), np.sqrt(100.*left), left/.08)
        self.last = now
        return self.v


def run_live(arm, pad, stick, ok, poses, axis, validate, save, *, clock=time.monotonic, sleep=time.sleep):
    drive = LiveDrive(poses, axis, arm.data['envelope_anchor_mm'])
    trace = []
    print('就绪。全部松开并回中，再按住 RB，推住右摇杆前后移动。回中或松 RB 停发，Ctrl+C 退出。', flush=True)
    try:
        while ok():
            begin = clock()
            poses = arm.sample()
            requested = stick.poll(pad)
            now = clock()
            validate(arm, poses)
            previous = drive.sign
            settling = drive.settling is not None
            v = drive.update(now, requested, poses, arm.data)
            if drive.sign and not previous:
                arm.trigger_ns = time.monotonic_ns()
                arm.jog_vector = drive.sign*drive.axis
                report = now
                print('连续前进' if drive.sign>0 else '连续后退', flush=True)
            if drive.sign or previous or (settling and trace):
                arm.publish(v)
                trace.append(dict(feedback_snapshot(arm.data), requested_mm_s=requested,
                                  speed_mm_s=drive.sign*v, axis=drive.axis.tolist()))
            if drive.sign and now-report >= .5:
                distance = (poses[0,:3,3]-drive.start[0]) @ drive.axis
                offset = (poses[0,:3,3]-drive.anchor) @ drive.axis
                print(f'本段位移 {distance:+.2f} mm，相对启动中心 {offset:+.2f} mm，'
                      f'指令速度 {drive.sign*v:+.1f} mm/s', flush=True)
                report = now
            if drive.stop_reason and not drive.sign and not settling:
                print(drive.stop_reason+'，请回中。', flush=True)
                drive.stop_reason = None
            if settling and drive.settling is None and trace:
                distance = (poses[0,:3,3]-drive.start[0]) @ drive.axis
                print(f'本段沿前向位移 {distance:+.3f} mm，保持回中后可继续。', flush=True)
                save(trace)
                trace.clear()
            sleep(max(0.,.02-(clock()-begin)))
        raise RuntimeError('ROS 已关闭')
    finally:
        if hasattr(arm,'trigger_ns') and ok():
            arm.publish(0.)
        if trace:
            save(trace)
