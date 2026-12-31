"""Independent RB + Y return in existing B-arm position mode. Right hand read-only."""
import argparse
from contextlib import ExitStack
import json
import os
import signal
import time

import numpy as np

from ros2.arm_delta_cmd.arm_delta_cmd.position_home import HOME_Q, HOME_RADIUS, HOLD, PREFIX, STOP
from . import fingers_only as fingers, flat_home as home, omi_wrist_jog as jog
from . import wuji_air as hand, wuji_pair as pair
from .arm_response import feedback_snapshot
from .receiver_preflight import inspect_receiver
from .resources import recording, require_hardware
from .wuji_air import require

Y = hand.KEYS[1]


class HomeArm(jog.RightArm):
    position_home = position_jog = True
    home_prefix = PREFIX

    def heartbeat(self, tag, held):
        self.msg.layout.dim[0].label = f'{self.home_prefix}{tag}:{time.monotonic_ns()}'
        self.msg.data = list(HOLD if held else STOP)
        self.pub.publish(self.msg)


def return_requested(pad, started):
    """Latch a fresh Y press for this trip only. Check RB on every poll."""
    held, down = fingers.guarded(pad)
    require((held | down) <= {Y}, '回位只允许 RB 和 Y')
    # A short tap can generate both edges within one poll. Holding or
    # pressing Y again during the trip must not restart or queue a return.
    return started or Y in down


def arrived(tcp, q):
    _,mm,deg = home.error(tcp)
    return mm <= .25 and deg <= .05 and np.max(abs(np.asarray(q)-HOME_Q)) <= .05


class Return:
    def __init__(self, arm, angles):
        self.arm = arm
        self.angles = angles.copy()
        self.tag = None
        self.rows = []
        self.ref = np.array(arm.data['reference_joint_deg'])
        self.anchor = np.array(arm.data['envelope_anchor_mm'])
        self.combo = getattr(arm,'position_combo',False)
        self.radius = (jog.MANUAL_ENVELOPE if getattr(arm,'manual_height',False)
                       else jog.LIVE_ENVELOPE if self.combo else HOME_RADIUS)
        self.origin = np.array(arm.data['tcp_pose'])[:3,3] if self.combo else self.anchor
        self.tick = 0

    def sample(self):
        poses = self.arm.sample(.04)
        fb = self.arm.data
        profile = 'position_combo' if self.combo else 'position_home'
        require(fb.get(profile) is True and np.array_equal(fb.get('home_q_deg'), HOME_Q)
                and fb.get('envelope_radius_mm') == self.radius
                and np.array_equal(fb['envelope_anchor_mm'],self.anchor), '回位接收端或存档不匹配')
        require(0 <= time.time_ns()-fb['host_ns'] < 30_000_000, '右臂反馈过期')
        require(np.linalg.norm(poses[:,:3,3]-self.anchor,axis=1).max()<self.radius
                and np.linalg.norm(poses[0,:3,3]-poses[1,:3,3])<.70, '回位跟踪或包络异常')
        if self.tag is None:
            pair.start_sample(poses,fb,wrist_jog=True)
            require(fb['home_tag']==fb['home_tick']==0 and fb['home_closed']
                    and np.array_equal(fb['reference_joint_deg'],self.ref)
                    and np.linalg.norm(poses[0,:3,3]-self.origin)<.1
                    and (not self.combo or fb['combo_closed']),
                    '回位起点变化或接收端未就绪')
        else:
            require(fb['home_tag'] in (0,self.tag) and (not fb['home_tag'] or not fb['home_closed'])
                    and fb['home_tick']>=self.tick, '回位中断或接收端变更')
        return poses

    def read_hand(self, states, diag):
        hand.status(diag, timeout=.03)
        q = hand.position(states)
        require(q.shape==(20,) and np.max(abs(q-self.angles)) < .01, '失能右手手型发生变化')
        return q

    def execute(self, pad, states, diag, *, requested=False):
        if requested:
            require(self.combo, '单独回位须重新按 RB 和 Y')
            print('右手已失能，正在回位。保持 RB，松开 RB 停止下发。',flush=True)
        else:
            fingers.wait_rb(pad,self.sample,states,diag)
            print('按住 RB，单击并松开 Y 自动回位。全程保持 RB，松开 RB 停止下发。',flush=True)
        deadline = time.monotonic()+30.
        stable = None
        try:
            while time.monotonic()<deadline:
                q = self.read_hand(states,diag)
                tcp = self.sample()[0]
                fb = self.arm.data
                if not return_requested(pad,requested or self.tag is not None):
                    continue
                now = time.monotonic()
                if self.tag is None:
                    self.tag = time.monotonic_ns()
                    progress = now
                    deadline = now+25.
                    last_report = now-1.
                if fb['home_tick']>self.tick:
                    progress = now
                    self.tick = fb['home_tick']
                require(now-progress<1.5,'回位参考停滞或未收到回位确认')
                self.rows.append(dict(feedback_snapshot(fb),hand_rad=q.tolist(),tick=self.tick))
                if fb['home_done'] and arrived(tcp,fb['q_deg']):
                    if stable is None:
                        stable = now
                    elif now-stable >= .5:
                        return tcp
                else:
                    stable = None
                self.arm.heartbeat(self.tag,True)
                if now-last_report>=1.:
                    print(home.report(tcp),flush=True)
                    last_report = now
            raise RuntimeError('等待 Y 或回位超时')
        finally:
            if self.tag is not None:
                self.arm.heartbeat(self.tag,False)


def session(stack, run):
    require_hardware()
    require(os.getenv('ROS_DOMAIN_ID')=='117' and os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')=='LOCALHOST',
            '请使用 position_home.sh')
    import rclpy as ros
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray
    from tools.real.position_home_sim import preview
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    ros.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(ros.shutdown)
    node = ros.create_node('position_home',enable_rosout=False,start_parameter_services=False)
    stack.callback(node.destroy_node)
    inspect_receiver(pair.TOPIC,timeout=8.,require_connected=True,expected_manual_rate=10.,
                     expected_limits=(HOME_RADIUS,jog.CM_TIMEOUT),existing_node=node)
    arm = HomeArm(node,ros)
    jog.start_feedback(arm,'右臂回位预检',zt=False)
    pair.network_check()
    _,states,diag = pair.open_right_hand(stack,observe_only=True)
    task = Return(arm,hand.position(states))
    tcp,ref = task.sample()
    print('右臂 B → 平掌悬停 01。'+home.report(tcp))
    if arrived(tcp,arm.data['q_deg']):
        print('已在回位容差内，无需下发。')
        return
    plan = preview(task.ref,ref,task.angles)
    print(f"模型检查 {plan['points']} 点，约 {plan['seconds']:.2f} 秒，基座 ΔY {plan['delta_y_mm']:+.2f} mm。"
          f"三指距模型海绵最低值 {plan['pad_min_mm']} mm。未检查现场障碍物。")
    pad = jog.open_pad(stack,'/dev/input/js0')
    pad.cplus_repeat_buttons_only = True
    if run:
        print('仅回位 B 臂，右手失能只读。确认双臂静止、左手道具稳固、右手空载悬空、'
              '全程净空、人员离开、无其他控制且独立急停可用，输入 HOME01 继续。',flush=True)
        require(input().strip()=='HOME01','取消')
        arm.pub = node.create_publisher(Float64MultiArray,pair.TOPIC,1)
        end = time.monotonic()+4.
        while not arm.pub.get_subscription_count() and time.monotonic()<end:
            ros.spin_once(node,timeout_sec=.02)
        require(arm.pub.get_subscription_count()==1,'需要唯一回位接收端')
        jog.start_feedback(arm,'确认后复核',zt=False)
    intervals = fingers.neutral_preflight(pad,task.sample,states,diag,task.angles,True)
    require(max(intervals)<.04,'回位反馈节奏不足')
    if not run:
        print('回位只读预检通过，未创建运动发布端。')
        return
    try:
        final = task.execute(pad,states,diag)
        print('平掌悬停 01 回位复核通过，请松开 RB。'+home.report(final))
    finally:
        if task.rows:
            path = recording(f'position_home_{task.rows[0]["host_ns"]}.json')
            with path.open('x') as out:
                json.dump(task.rows,out,allow_nan=False)
            print('回位记录',path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['check','run'])
    args = parser.parse_args()
    try:
        with ExitStack() as stack:
            session(stack,args.action=='run')
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt,EOFError,SystemExit) as exc:
        raise SystemExit(f'回位退出，请松开按键并核对右臂。{exc}') from None


if __name__=='__main__':
    main()
