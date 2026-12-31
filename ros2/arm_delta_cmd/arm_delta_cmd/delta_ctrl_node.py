#!/usr/bin/env python3
"""
接收 10Hz 六维增量话题 (X Y Z RX RY RZ, mm/度)，
以 200Hz 控制频率转换为关节角指令控制天机 (Marvin) 机械臂。

流程:
  1. 连接机械臂后先标定 TCP: 调用 Tcp04.calibrate_tcp_tool()
     (移植自 FX_Robot_Kine_CalibrateTcpTool)。默认 identity 标定 (TCP=法兰);
     传入 tool_xyzabc 参数则按手量工具尺寸标定, 增量作用在标定出的 TCP 上
  2. OMI 默认不连接；显式授权连接后沿用原版 start_mode=3（关节阻抗）
  3. 订阅 /omi/action/decision (std_msgs/Float64MultiArray,
     data = [X, Y, Z, RX, RY, RZ])
  话题控制: 手柄和策略分别将增量乘以各自的 command_rate 换算为速度。
  200Hz 每周期按速度 / ctrl_rate 做一次 IK、限幅与包络检查后立即下发。
  持续保持最近速度, 直到新速度、零指令、断流超时或运动保护触发。
  策略保留触觉保护与后退速度限制; 手动输入沿用原有保护边界。
  delta_splits 为兼容保留, 不再决定话题控制的步长或执行时长。

  另以 sdk_feedback_rate 发布 /tj/info/sdk_feedback (JSON): 同一 RT 快照的
  关节反馈/外扰力矩、接收端参考关节与 TCP 位姿, 以及由雅可比换算的 TCP 六维载荷估计。

依赖: 仅 SDK00040800 (sdk04_dir 或 OMI_SDK04_DIR 指定)；仅授权连接时导入。
旧 03 Arm_control 路径已移除；迁移差异见 docs/design/sdk04-migration-20261030.md。
"""

import collections
from functools import wraps
import math
import json
import os
import signal
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger, SetBool
from marvin_msgs.msg import Jointfeedback
from geometry_msgs.msg import PoseStamped, WrenchStamped
from .wrist_step import PAIR_START_DEG, WRIST_JOG_START_DEG, WALK_SECONDS, ZStep
from .wrist_step import POSITION_LABEL, PositionStart, verify_position_ratios, rt_advanced
from .wrist_step import POSITION_FAST_LABEL, POSITION_FAST_SPEED
from .wrist_step import PositionSegment, CplusSegment, CM_TIMEOUT, CM_SPEED, LIVE_ENVELOPE
from .position_home import HOME_Q, HOME_RADIUS, PositionHome
from . import cplus_control, cplus_height
from .tactile_guard import TactileGuard
from .sdk04 import tcp_wrench_from_joint_torque, controller_state_fault
from .joint_impedance import PROJECT_K, PROJECT_D, validate_joint_impedance, matches_project
import tf2_ros
from geometry_msgs.msg import TransformStamped

# The SDK04 vendor library is loaded only after explicit motion authorization.
# The archived SDK remains outside Git, under vendor/essential/teleop/tianji_v0408/original.
FRAME_BASE = 0
FRAME_TCP = 1


# ---------- 安全防护 ----------
# 指令-反馈偏差监护: 任一关节指令与反馈偏差超过该值(度)持续超限即停发。
# 防止指令迭代从错误起点出发后一路错下去。
MAX_CMD_FB_ERR_DEG = 15.0
# 连续偏差超限次数达到即触发停发(排除瞬时抖动)
CMD_FB_ERR_STRIKES = 10

# 接收端模式参数沿用旧编号; Robot04.switch_mode 映射为 SDK04 位置(1)/关节阻抗(2)
# 原写死的回位姿态 (弧度值换算为度, 保留全部精度)
DEFAULT_HOME_JOINTS_DEG = tuple(math.degrees(v) for v in (
    1.36784420538524, -1.3972774378908723, -0.8460047216729514, -1.4080845166192213,
    -0.26412765702130986, -0.1478974554847475, 0.6224018645536978))
STATE_POSITION = 1      # 位置跟随
STATE_TORQUE = 3        # 关节阻抗 (不是 SDK04 的 FX_STATE_IMP_CART=3)
STATE_PD = 4            # PD 前馈 (SDK04 FX_STATE_PD=11); 厂家的遥操作模式, 需控制器 robot.ini JointPIDCtlType=1
STATE_CART = 5          # 笛卡尔阻抗 (SDK04 FX_STATE_IMP_CART=3); 仍下发关节目标, 控制器在末端位姿上加弹簧


def feedback_protected(callback):
    """Bad SDK snapshots halt command generation instead of killing a ROS timer."""
    @wraps(callback)
    def guarded(self,*args,**kwargs):
        try:return callback(self,*args,**kwargs)
        except (RuntimeError,OSError) as exc:
            self._latch_feedback_fault(str(exc))
            return None
    return guarded


def pair_start_reference(robot, arm_index, tool=None, *, wrist_jog=False, position_start=None):
    """Validate fresh RT feedback without writing a joint target."""
    if arm_index != 1:
        raise RuntimeError('只允许 B 臂联动')
    history=[]
    expected = 1 if position_start is not None else 2
    limits = WRIST_JOG_START_DEG if wrist_jog and expected == 2 else PAIR_START_DEG
    j1_history = []
    offsets=[]
    failure=None
    previous=previous_time=None
    for i in range(100):
        if i: time.sleep(.01)
        fb=robot.load_feedback(arm_index)
        st=fb['controller_state']
        now=time.monotonic()
        if ((st['cur'],st['cmd'],st['err'])!=(expected,expected,0)
                or (previous is not None and not rt_advanced(previous,fb['rt_frame'],(now-previous_time)*1000))):
            raise RuntimeError('右臂启动时模式异常或反馈未更新')
        previous,previous_time=fb['rt_frame'],now
        if position_start is not None:
            position_start.observe(fb, now)
            ref = position_start.anchor
        else:
            ref = fb['controller_cmd_deg']
        measured = fb['q_deg']
        if any(v is None or len(v)!=7 or not all(math.isfinite(x) for x in v)
               for v in (ref,measured)):
            raise RuntimeError('B 臂目标或反馈关节角无效')
        offsets.append([x-y for x,y in zip(ref,measured)])
        for n,delta in enumerate(offsets[-1],1):
            limit=limits[n-1]
            if abs(delta)>=limit-1e-10 and failure is None:
                # Latch the first violation, even if later samples recover.
                failure=f'J{n} 偏差 {delta:+.5f}°，启动限值 {limit:.2f}°'
        j1_history.append((ref[0], measured[0], offsets[-1][0]))
        history.append((ref[1],measured[1],ref[1]-measured[1]))
    if failure:
        print('启动已拒绝，100 帧只读诊断，角度单位为度。',flush=True)
        for n,col in enumerate(zip(*offsets),1):
            print(f'J{n} 末帧目标 {ref[n-1]:+.5f} 实测 {measured[n-1]:+.5f} '
                  f'偏差均值 {sum(col)/len(col):+.5f} 范围 [{min(col):+.5f}, {max(col):+.5f}] '
                  f'峰峰值 {max(col)-min(col):.5f}',flush=True)
        if isinstance(tool,dict):
            for key in ('joint_k','joint_d'):
                print(key,tool.get(key,'未读取'),flush=True)
        raise RuntimeError(failure)
    if wrist_jog and any(abs(row[2]) >= PAIR_START_DEG[0] for row in j1_history):
        if any(max(col)-min(col)>=.01 for col in zip(*j1_history)):
            raise RuntimeError('J1 目标、实测或偏差变化达到 0.01°，拒绝启动')
        print(f'右腕水平单步，J1 静态偏差 {j1_history[-1][2]:+.5f}°，'
              f'启动限值 {limits[0]:.2f}°，100 帧稳定性通过。', flush=True)
    if any(max(col)-min(col)>=.01 for col in zip(*history)):
        raise RuntimeError('J2 目标、实测或偏差变化达到 0.01°，拒绝启动')
    return ref,history[-1][2]


class DeltaCtrlNode(Node):
    def __init__(self):
        super().__init__('delta_ctrl_node')

        # ---------- 参数 ----------
        self.declare_parameter('robot_ip', '192.168.14.190')
        self.declare_parameter('sdk04_dir', '')
        self.declare_parameter('motion_diagnostics', False)
        # Explicit startup-only HIL diagnostic: no runtime target can reach SDK.
        # Feedback unavailability is injected at the adapter boundary, not by
        # breaking the robot network or changing the controller's native mode.
        self.declare_parameter('qualification_static_test', False)
        self.declare_parameter('arm', 'A')              # A / B
        self.declare_parameter('delta_topic', '/omi/action/decision')
        self.declare_parameter('manual_delta_topic', '/omi/action/manual_decision')
        self.declare_parameter('hil_manual_receipts', True)  # tagged human-collection protocol
        self.declare_parameter('ctrl_rate', 200.0)      # Hz
        self.declare_parameter('policy_command_rate', 10.0)  # Hz, 策略增量对应的输入周期
        self.declare_parameter('manual_command_rate', 10.0)  # Hz, 手柄增量对应的输入周期
        self.declare_parameter('manual_timeout', 0.25)      # s, 速度保持的断流期限
        # s, 手柄速度一阶平滑时间常数; 0=关闭(原行为)。3D 鼠标约 10Hz 发送, 每条直接成为速度会
        # 产生 0.1s 台阶; 平滑后速度连续变化, 松开鼠标也平滑减速。保护性停止仍立即清零。
        self.declare_parameter('manual_smoothing_s', 0.0)
        # 关节阻抗模式切换时的速度/加速度百分比 (控制器内部规划), 原值 10/10
        self.declare_parameter('imp_vel_acc_pct', [10.0, 10.0])
        # PD 前馈模式 (start_mode=4) 的速度/加速度百分比; 厂家建议 100 以免限制轨迹。前馈周期 = 1000/ctrl_rate ms
        self.declare_parameter('pd_vel_acc_pct', [100.0, 100.0])
        # 笛卡尔阻抗 (start_mode=5): [x,y,z (N/m), rx,ry,rz (N·m/rad), 零空间]; 默认取本机此前的控制器配置回读值
        self.declare_parameter('cart_k', [3000.0, 3000.0, 3000.0, 100.0, 100.0, 100.0, 20.0])
        self.declare_parameter('cart_d', [0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 1.0])
        self.declare_parameter('cart_ref', 'base')            # 刚度轴: base=基座坐标轴, tcp=工具坐标轴
        self.declare_parameter('cart_vel_acc_pct', [10.0, 10.0])
        # 诊断: 后台线程读 1kHz RT, 记录控制器收到新目标的帧号 (需 motion_diagnostics), 默认关闭
        self.declare_parameter('arrival_probe', False)
        # 诊断: 1kHz 逐帧 CSV (控制器收到的目标/实际位置/速度/伺服指令/外力矩); 非空即启用探针线程
        self.declare_parameter('rt_log_path', '')
        # 关节偏置/摩擦补偿 (仅关节阻抗/PD): 下发目标 = IK 目标 - (偏置 + 摩擦·运动方向)/K, 平滑过渡、限幅。
        # 参数按静止时实测的外力矩填写 (fb_ext_torque 单位/符号): 偏置 = 两个方向停住时的平均, 摩擦 = 半差,
        # 正向运动后外力矩更负则摩擦为负。默认 0 = 关闭。IK/FK 迭代起点不含偏移。
        self.declare_parameter('comp_ext_bias_nm', [0.0] * 7)
        self.declare_parameter('comp_ext_friction_nm', [0.0] * 7)
        self.declare_parameter('comp_tau_s', 0.1)
        self.declare_parameter('comp_deadband_deg', 0.01)
        self.declare_parameter('comp_max_deg', 0.5)
        self.declare_parameter('delta_timeout', 0.25)    # s, 超时无增量则停止发送
        self.declare_parameter('max_step_deg', 2.0)     # 单步目标最大关节角步进(度), 安全限幅
        self.declare_parameter('enable_publish_joint_state', True)
        # 末端工具位姿发布频率 (Hz), 0=不发布 /tj/info/eef_left
        self.declare_parameter('eef_publish_rate', 50.0)
        # /tj/info/sdk_feedback 发布频率 (Hz), 0=关闭; 只读反馈, 不改变控制
        self.declare_parameter('sdk_feedback_rate', 100.0)
        self.declare_parameter('connect_on_start', False)
        self.declare_parameter('motion_authorized', False)
        # 每条 /delta_cmd 切分的子增量个数 (200Hz 下发, 20 步 = 10Hz 增量的 0.1s)
        self.declare_parameter('delta_splits', 20)
        # 增量表达坐标系: 'base'=沿机器人 Base 轴; 'tcp'=沿当前 TCP 自身轴
        self.declare_parameter('delta_frame', 'base')
        # Opt-in, policy-only guard. Manual input has a separate trusted topic.
        self.declare_parameter('tactile_guard_enabled', False)
        self.declare_parameter('tactile_force_limit', 2.0)
        self.declare_parameter('tactile_torque_limit', 0.5)
        self.declare_parameter('tactile_timeout', 0.2)
        self.declare_parameter('tactile_retreat_step_mm', 0.2)
        self.declare_parameter('tactile_retreat_speed_mm_s', 2.0)
        # TCP 标定: 'identity'=TCP 与法兰重合 (无视觉输入时的默认);
        # 'measure'=用 tool_xyzabc 参数 (法兰系 [x,y,z,A,B,C], mm/度) 手量标定
        self.declare_parameter('calib_mode', 'identity')
        self.declare_parameter('tool_xyzabc', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        # 工具动力学参数 (set_tool dynamicParams, 10 个):
        # [质量M, 质心mx,my,mz (mm), 惯量ixx,ixy,ixz,iyy,iyz,izz]
        # 连接时与当前 TCP 标定对应的工具运动学一起下发到控制器
        self.declare_parameter(
            'tool_dynamic_params',
            [1.3, 0.0, 0.0, 70.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        # 工作空间包络半径 (mm): TCP 相对启动位置超出该球形范围则拒绝增量, 0=禁用
        self.declare_parameter('envelope_radius_mm', 100.0)
        # Home 目标关节角 (度, SDK 关节顺序); 默认为原写死的回位姿态, 现场可用 save_home 记录新值
        self.declare_parameter('home_joints_deg', list(DEFAULT_HOME_JOINTS_DEG))
        self.declare_parameter('alternate_home_file', '')
        # 启动模式: 3=关节阻抗 (低刚度, 末端可手推柔顺), 1=位置跟随
        self.declare_parameter('start_mode', 3)
        # M6 Lite A/B joint impedance. Reuse-only sessions never write gains.
        self.declare_parameter('imp_k', list(PROJECT_K))
        self.declare_parameter('imp_d', list(PROJECT_D))
        # eef 位姿表达坐标系: FK 只能给出臂基坐标系位姿, 机器人根坐标系
        # (如 base_link) 与臂基之间存在安装偏移, 通过 /tf 查询 root_frame ->
        # arm_base_frame 的变换并左乘 (发布 /tj/info/eef_left 用)。
        # arm_base_frame 留空则按 arm 参数自动推断: A->Base_L, B->Base_R
        self.declare_parameter('root_frame', 'base_link')
        self.declare_parameter('arm_base_frame', '')
        # base_link -> 臂基安装变换来源:
        #   'urdf'   = 按 Stand URDF J1 安装姿态/高度发布静态 TF; 左臂 Y 已修正
        #              (左: xyz(0, 0.0260, 1.121) rpy(-90°,0,0), Y 为现场修正值;
        #               右: xyz(0, -0.2005, 1.121) rpy(+90°,0,0))
        #   'none'   = 不发布, 依赖外部节点提供 root_frame -> arm_base_frame
        self.declare_parameter('publish_root_tf', 'urdf')

        self.robot_ip = self.get_parameter('robot_ip').value
        self.sdk04_dir = str(self.get_parameter('sdk04_dir').value)
        self.motion_diagnostics = bool(self.get_parameter('motion_diagnostics').value)
        self.motion_diag_rx = self.motion_diag_nonzero = self.motion_diag_ticks = 0
        self.motion_diag_last_input = None
        self.motion_diag_last_printed = None
        self.arm = self.get_parameter('arm').value
        self.delta_topic = self.get_parameter('delta_topic').value
        self.manual_delta_topic = self.get_parameter('manual_delta_topic').value
        if self.manual_delta_topic == self.delta_topic:
            raise ValueError('manual_delta_topic and delta_topic must differ')
        self.ctrl_rate = float(self.get_parameter('ctrl_rate').value)
        self.delta_timeout = float(self.get_parameter('delta_timeout').value)
        self.policy_command_rate = float(self.get_parameter('policy_command_rate').value)
        self.manual_command_rate = float(self.get_parameter('manual_command_rate').value)
        self.manual_timeout = float(self.get_parameter('manual_timeout').value)
        self.manual_smoothing_s = float(self.get_parameter('manual_smoothing_s').value)
        self.imp_vel_acc_pct = [float(v) for v in self.get_parameter('imp_vel_acc_pct').value]
        if not (math.isfinite(self.manual_smoothing_s) and 0. <= self.manual_smoothing_s <= 1.):
            raise ValueError('manual_smoothing_s must be within [0, 1] s')
        if len(self.imp_vel_acc_pct) != 2 or not all(1. <= v <= 100. for v in self.imp_vel_acc_pct):
            raise ValueError('imp_vel_acc_pct must be two percentages in [1, 100]')
        self.pd_vel_acc_pct = [float(v) for v in self.get_parameter('pd_vel_acc_pct').value]
        self.cart_k = [float(v) for v in self.get_parameter('cart_k').value]
        self.cart_d = [float(v) for v in self.get_parameter('cart_d').value]
        self.cart_ref = str(self.get_parameter('cart_ref').value)
        self.cart_vel_acc_pct = [float(v) for v in self.get_parameter('cart_vel_acc_pct').value]
        if len(self.cart_k) != 7 or len(self.cart_d) != 7 or not all(math.isfinite(v) and v >= 0 for v in self.cart_k + self.cart_d):
            raise ValueError('cart_k / cart_d must be 7 finite non-negative values')
        if self.cart_ref not in ('base', 'tcp'):
            raise ValueError("cart_ref must be 'base' or 'tcp'")
        if len(self.cart_vel_acc_pct) != 2 or not all(1. <= v <= 100. for v in self.cart_vel_acc_pct):
            raise ValueError('cart_vel_acc_pct must be two percentages in [1, 100]')
        self.comp_bias = [float(v) for v in self.get_parameter('comp_ext_bias_nm').value]
        self.comp_friction = [float(v) for v in self.get_parameter('comp_ext_friction_nm').value]
        self.comp_tau = float(self.get_parameter('comp_tau_s').value)
        self.comp_deadband = float(self.get_parameter('comp_deadband_deg').value)
        self.comp_max = float(self.get_parameter('comp_max_deg').value)
        if len(self.comp_bias) != 7 or len(self.comp_friction) != 7 or not all(
                math.isfinite(v) and abs(v) <= 5. for v in self.comp_bias + self.comp_friction):
            raise ValueError('comp_ext_bias_nm / comp_ext_friction_nm must be 7 finite values within ±5 N·m')
        if not (0 < self.comp_tau <= 1. and 0 <= self.comp_deadband <= .5 and 0 <= self.comp_max <= 1.):
            raise ValueError('comp_tau_s (0,1], comp_deadband_deg [0,0.5], comp_max_deg [0,1]')
        self.comp_direction = [0.0] * 7
        self.comp_extreme = None
        self.comp_offset = [0.0] * 7
        self.rt_log_path = str(self.get_parameter('rt_log_path').value)
        self.arrival_probe_enabled = bool(self.get_parameter('arrival_probe').value) or bool(self.rt_log_path)
        self.arrival_probe = None
        if len(self.pd_vel_acc_pct) != 2 or not all(1. <= v <= 100. for v in self.pd_vel_acc_pct):
            raise ValueError('pd_vel_acc_pct must be two percentages in [1, 100]')
        self.max_step_deg = float(self.get_parameter('max_step_deg').value)
        self.delta_splits = int(self.get_parameter('delta_splits').value)
        self.pub_js = bool(self.get_parameter('enable_publish_joint_state').value)
        self.connect_on_start = bool(self.get_parameter('connect_on_start').value)
        self.motion_authorized = bool(self.get_parameter('motion_authorized').value)
        self.qualification_static_test = bool(self.get_parameter('qualification_static_test').value)
        if self.connect_on_start and not self.motion_authorized:
            raise ValueError('connect_on_start requires motion_authorized=true: startup changes robot mode')
        self.delta_frame = str(self.get_parameter('delta_frame').value).lower()
        self.tactile_guard = TactileGuard(
            enabled=bool(self.get_parameter('tactile_guard_enabled').value),
            force_limit=float(self.get_parameter('tactile_force_limit').value),
            torque_limit=float(self.get_parameter('tactile_torque_limit').value),
            timeout=float(self.get_parameter('tactile_timeout').value),
            retreat_step_mm=float(self.get_parameter('tactile_retreat_step_mm').value))
        if self.tactile_guard.enabled and self.delta_frame != 'base':
            raise ValueError('tactile guard requires delta_frame=base: retreat is SDK base -X')
        self.tactile_retreat_speed_mm_s = float(self.get_parameter('tactile_retreat_speed_mm_s').value)
        if not math.isfinite(self.tactile_retreat_speed_mm_s) or self.tactile_retreat_speed_mm_s <= 0:
            raise ValueError('tactile_retreat_speed_mm_s must be finite and positive')
        self.calib_mode = str(self.get_parameter('calib_mode').value).lower()
        self.tool_xyzabc = [float(v) for v in self.get_parameter('tool_xyzabc').value]
        self.tool_dynamic_params = [float(v) for v in self.get_parameter('tool_dynamic_params').value]
        # 工作空间包络: 相对启动时 TCP 位置的球形限位 (mm), 0=禁用
        self.envelope_radius_mm = float(self.get_parameter('envelope_radius_mm').value)
        self.home_joints_deg = [float(v) for v in self.get_parameter('home_joints_deg').value]
        if len(self.home_joints_deg) != 7 or not all(math.isfinite(v) for v in self.home_joints_deg):
            raise ValueError('home_joints_deg must have seven finite values (degrees)')
        self.alternate_home_joints_deg = None
        alternate_file = self.get_parameter('alternate_home_file').value
        if alternate_file:
            with open(alternate_file) as f:
                record = json.load(f)
            joints = record.get('q_deg')
            if (record.get('schema') != 'insertion-v2-home-v1' or not isinstance(joints, list)
                    or len(joints) != 7 or not all(type(v) in (int, float) and math.isfinite(v) for v in joints)):
                raise ValueError('alternate_home_file requires seven finite joint angles in degrees')
            self.alternate_home_joints_deg = joints
        self.start_mode = int(self.get_parameter('start_mode').value)
        self.imp_k = [float(v) for v in self.get_parameter('imp_k').value]
        self.imp_d = [float(v) for v in self.get_parameter('imp_d').value]
        self.root_frame = str(self.get_parameter('root_frame').value)
        self.arm_base_frame = str(self.get_parameter('arm_base_frame').value)
        if self.start_mode not in (STATE_POSITION, STATE_TORQUE, STATE_PD, STATE_CART):
            raise ValueError(
                f"start_mode 参数必须是 1 (位置跟随)、3 (关节阻抗)、4 (PD 前馈) 或 5 (笛卡尔阻抗), got {self.start_mode}")
        if len(self.imp_k) != 7 or len(self.imp_d) != 7:
            raise ValueError('imp_k / imp_d 必须是 7 元素列表')
        if self.start_mode == STATE_TORQUE:
            validate_joint_impedance(self.imp_k, self.imp_d)

        for name, value in [('ctrl_rate', self.ctrl_rate),
                            ('delta_timeout', self.delta_timeout),
                            ('policy_command_rate', self.policy_command_rate),
                            ('manual_command_rate', self.manual_command_rate),
                            ('manual_timeout', self.manual_timeout),
                            ('max_step_deg', self.max_step_deg)]:
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        if not math.isfinite(self.envelope_radius_mm) or self.envelope_radius_mm < 0:
            raise ValueError('envelope_radius_mm must be nonnegative and finite')
        if len(self.tool_xyzabc) != 6 or not all(math.isfinite(v) for v in self.tool_xyzabc):
            raise ValueError('tool_xyzabc must have six finite values')
        if len(self.tool_dynamic_params) != 10 or not all(
                math.isfinite(v) for v in self.tool_dynamic_params):
            raise ValueError('tool_dynamic_params must have ten finite values')
        if not all(math.isfinite(v) for v in self.imp_k + self.imp_d):
            raise ValueError('imp_k and imp_d must be finite')
        if self.delta_frame not in ('tcp', 'base'):
            raise ValueError(f"delta_frame 参数必须是 'tcp' 或 'base', got '{self.delta_frame}'")
        if self.calib_mode not in ('identity', 'measure'):
            raise ValueError(f"calib_mode 参数必须是 'identity' 或 'measure', got '{self.calib_mode}'")
        if self.delta_splits < 1:
            raise ValueError(f'delta_splits 必须 >= 1, got {self.delta_splits}')
        self.xbox_frames = self.manual_delta_topic == '/omi/xbox0408/frames_v1'
        self.position_jog = os.environ.get('WUJI_POSITION_JOG_ONLY') == '1'
        self.position_fast = self.position_jog and os.environ.get('WUJI_POSITION_JOG_FAST') == '1'
        self.position_live = os.environ.get('WUJI_POSITION_LIVE') == '1'
        self.segment = (PositionSegment(live=self.position_live)
                        if os.environ.get('WUJI_POSITION_JOG_10') == '1' else None)
        self.manual_height = os.environ.get('WUJI_CPLUS_ONCE') == 'height70'
        self.position_combo = self.manual_height or os.environ.get('WUJI_CPLUS_ONCE') == 'control'
        self.position_repeat = self.position_combo or os.environ.get('WUJI_CPLUS_ONCE') == 'repeat'
        self.position_once = self.position_repeat or os.environ.get('WUJI_CPLUS_ONCE') == '1'
        self.position_home = os.environ.get('WUJI_POSITION_HOME') == '1'
        if self.position_home:
            if (not self.segment or self.position_live or self.position_once or self.manual_smoothing_s != 0.
                    or self.arm != 'B' or self.max_step_deg < .05):
                raise ValueError('独立回位只能使用专用 B 臂位置接收端')
            self.segment = PositionHome()
        if self.position_once:
            if not self.segment or self.position_live or self.manual_smoothing_s != 0.:
                raise ValueError('单轮联动需要独立位置接收端')
            self.segment = (cplus_height.HeightSegment(manual=True) if self.manual_height
                            else cplus_control.walk_segment() if self.position_combo
                            else CplusSegment(repeat=self.position_repeat))
        if self.position_live and not self.segment:
            raise ValueError('连续移动需要 position-live 接收端')
        if self.segment and (not self.position_jog or self.position_fast):
            raise ValueError('10 mm/s 档只能使用专用位置接收端')
        if self.position_jog and not (
                self.xbox_frames and self.start_mode == STATE_POSITION and
                os.environ.get('WUJI_PAIR_ONLY') == os.environ.get('WUJI_WRIST_JOG_ONLY') == '1'
                and os.environ.get('OMI_XBOX_REUSE_STATE') == '1'
                and self.manual_command_rate == 10. and self.manual_timeout == (CM_TIMEOUT if self.segment else .12)
                and self.envelope_radius_mm == (HOME_RADIUS if self.position_home else
                                                cplus_height.MANUAL_ENVELOPE if self.manual_height else
                                                LIVE_ENVELOPE if self.position_live or self.position_repeat else 21.)
                and self.ctrl_rate == 200.):
            raise ValueError('位置点动只允许专用右臂接收端沿用已有状态')
        self.manual_frame = FRAME_BASE
        self.z_step = ZStep()
        if self.xbox_frames and (self.arm != 'B' or self.delta_frame != 'base'
                or self.calib_mode != 'identity' or self.manual_smoothing_s != 0):
            raise ValueError('Xbox frames require B, base, identity TCP and no smoothing')
        self.frame = FRAME_TCP if self.delta_frame == 'tcp' else FRAME_BASE

        if self.arm not in ('A', 'B'):
            raise ValueError(f"arm 参数必须是 'A' 或 'B', got '{self.arm}'")
        self.arm_idx = 0 if self.arm == 'A' else 1
        # 臂基 TF frame 名: 与控制器 /tf 树的命名一致 (Base_L / Base_R)
        if not self.arm_base_frame:
            self.arm_base_frame = 'Base_L' if self.arm == 'A' else 'Base_R'

        # ---------- 共享状态 (须在 _connect_robot 之前创建, _set_mode 会用到) ----------
        self.lock = threading.Lock()
        self.traj_queue = []            # 200Hz 待执行子增量队列 (每项: 平移 mm, 旋转 deg)
        self.have_goal = False
        self.queue_is_retreat = False
        self.manual_velocity = [0.0] * 6  # mm/s, deg/s; 手柄话题专用
        self.manual_velocity_smoothed = [0.0] * 6  # 实际使用的手柄速度 (manual_smoothing_s>0 时)
        self.command_send_times = collections.deque(maxlen=4000)  # motion_diagnostics: 指令发送时刻
        self.policy_velocity = [0.0] * 6
        self.last_policy_time = time.monotonic()
        self.last_manual_time = time.monotonic()
        self.queue_source = 'policy'
        self.guard_generation = 0
        self.pending_guard_hold = False
        self.feedback_fault = None
        self.feedback_fault_generation = 0
        self.last_delta_time = self.get_clock().now()
        self.cmd_fb_err_strikes = 0
        # 启动锚点: TCP 位置包络以连接时的位形为基准
        self.tcp_anchor = None
        # 当前目标关节角 (度): 连接成功后会被 _connect_robot / _set_mode
        # 重置为机械臂真实反馈, 这里只是未连接 (connect_on_start:=false) 时的占位
        self.cur_joints = [0.0] * 7

        # ---------- 机械臂 SDK ----------
        self.robot = None
        self.dcss = None
        self.kine = None
        if self.connect_on_start:
            try:
                self._connect_robot()
            except Exception:
                if self.robot is not None:
                    try:
                        self.robot.release_robot()
                    except Exception as cleanup_error:
                        self.get_logger().error(f'release_robot after startup failure: {cleanup_error}')
                    finally:
                        self.robot = None
                raise

        # ---------- ROS I/O ----------
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,   # 只保留最新一条增量, 旧增量直接丢弃
        )
        self.hil_pending = None
        self.hil_receipt_pub = self.create_publisher(String, '/omi/action/receipt', 10)
        self.sub = self.create_subscription(
            Float64MultiArray, self.delta_topic, self.hil_delta_callback, qos)
        self.manual_sub = self.create_subscription(
            Float64MultiArray, self.manual_delta_topic, self.manual_delta_callback, qos)

        self.home_srv = None if self.position_jog else self.create_service(
            Trigger, '/delta_ctrl_node/home_poses', self.home_poses_callback)
        if not self.position_jog and self.alternate_home_joints_deg is not None:
            self.alternate_home_srv = self.create_service(
                Trigger, '/delta_ctrl_node/alternate_home_poses', self.alternate_home_poses_callback)
        if self.qualification_static_test:
            self.qualification_fault_srv = self.create_service(SetBool,
                '/delta_ctrl_node/qualification_feedback_unavailable', self.qualification_feedback_callback)
        if self.tactile_guard.enabled:
            self.tactile_subs = [self.create_subscription(
                WrenchStamped, '/omi/tactile_grid24x16/' + side + '/wrench',
                lambda msg, side=side: self.tactile_callback(side, msg),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
                for side in ('a', 'b')]
            self.guard_baseline_srv = self.create_service(
                Trigger, '/delta_ctrl_node/capture_tactile_baseline', self.guard_baseline_callback)
            self.guard_reset_srv = self.create_service(
                Trigger, '/delta_ctrl_node/reset_tactile_guard', self.guard_reset_callback)
            self.guard_pub = self.create_publisher(String, '/omi/safety/tactile_guard', 1)
            self.guard_timer = self.create_timer(0.1, self.publish_guard_status)

        if self.pub_js:
            self.js_pub = self.create_publisher(Jointfeedback, '/tj/info/joint_feedback', 10)
            self.js_timer = self.create_timer(0.02, self.publish_joint_state)  # 50Hz

        # 左臂末端工具位姿 (基坐标系, xyz 单位 m, 姿态四元数)
        self.eef_rate = float(self.get_parameter('eef_publish_rate').value)
        if self.eef_rate > 0:
            # base_link -> 臂基安装变换 (URDF J1 原点), 程序内直接复合,
            # 不经 TF 回环 (见 _root_mount_matrix)
            self.root_mount = self._root_mount_matrix()
            # 静态 TF 仅供 RViz 等外部显示; eef_left 复合不依赖它
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self._publish_root_mount_tf()
            self.eef_pub = self.create_publisher(PoseStamped, '/tj/info/eef_left', 10)
            self.eef_timer = self.create_timer(
                1.0 / self.eef_rate, self.publish_eef_pose)
            self.get_logger().info(
                f'eef_left 发布启用: {self.root_frame} <- {self.arm_base_frame} '
                f'(SDK TCP FK @臂基系 -> 固定安装变换复合)')

        # SDK04 原始反馈 + TCP 六维载荷估计 (只读, JSON)
        self.sdk_feedback_rate = float(self.get_parameter('sdk_feedback_rate').value)
        if not math.isfinite(self.sdk_feedback_rate) or self.sdk_feedback_rate < 0:
            raise ValueError('sdk_feedback_rate must be nonnegative and finite')
        self.sdk_tool = None
        self.sdk_tool_read_ns = None
        if self.sdk_feedback_rate > 0:
            self.sdk_feedback_pub = self.create_publisher(String, '/tj/info/sdk_feedback', 10)
            self.sdk_feedback_timer = self.create_timer(
                1.0 / self.sdk_feedback_rate, self.publish_sdk_feedback)

        # 200Hz 控制定时器
        self.ctrl_timer = self.create_timer(
            1.0 / self.ctrl_rate, self.ctrl_loop,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        if self.motion_diagnostics:
            self.motion_diag_timer = self.create_timer(1., self.motion_diagnostics_tick)

        self.get_logger().info(
            f'delta_ctrl_node 启动: arm={self.arm}, ip={self.robot_ip}, '
            f'rate={self.ctrl_rate}Hz, topic={self.delta_topic}, '
            f'manual_topic={self.manual_delta_topic}, '
            f'manual_command_rate={self.manual_command_rate}Hz, '
            f'manual_timeout={self.manual_timeout}s, '
            f'policy_command_rate={self.policy_command_rate}Hz, policy_timeout={self.delta_timeout}s')

    # ---------------- Receiver-owned tactile protection ----------------
    def _check_tactile_guard(self):
        """Called with self.lock held; watchdog also runs without new actions."""
        state = self.tactile_guard.evaluate(time.monotonic())
        new_trip = self.guard_generation != self.tactile_guard.generation
        policy_queue = self.queue_source == 'policy'
        blocked_queue = (policy_queue and self.have_goal and state not in ('clear', 'disabled') and
                         not (state == 'latched' and self.queue_is_retreat))
        self.guard_generation = self.tactile_guard.generation
        if (new_trip and policy_queue and self.have_goal) or blocked_queue:
            self.guard_generation = self.tactile_guard.generation
            self.traj_queue = []
            self.have_goal = False
            self.queue_is_retreat = False
            self.policy_velocity = [0.0] * 6
            self.pending_guard_hold = self.robot is not None
            self.hil_finish('tactile_guard', accepted=False)
            self.get_logger().warn('Tactile guard: ' + self.tactile_guard.reason)
        return state

    def tactile_callback(self, side, msg):
        w = msg.wrench
        values = [w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z]
        with self.lock:
            self.tactile_guard.update(side, values, time.monotonic())
            self._check_tactile_guard()

    def guard_baseline_callback(self, request, response):
        with self.lock:
            if self.have_goal or self.pending_guard_hold:
                response.success, response.message = False, 'stop motion before baseline capture'
            else:
                response.success, response.message = self.tactile_guard.capture_baseline(time.monotonic())
                self.guard_generation = self.tactile_guard.generation
        return response

    def guard_reset_callback(self, request, response):
        with self.lock:
            if self.have_goal or self.pending_guard_hold:
                response.success, response.message = False, 'stop retreat/hold before reset'
            else:
                response.success, response.message = self.tactile_guard.reset(time.monotonic())
                self.guard_generation = self.tactile_guard.generation
        return response

    def publish_guard_status(self):
        with self.lock:
            self._check_tactile_guard()
            status = self.tactile_guard.status(time.monotonic())
            status['pending_feedback_hold'] = self.pending_guard_hold
            status['retreat_speed_mm_s'] = self.tactile_retreat_speed_mm_s
            status['scope'] = 'policy_only'
            status['queue_source'] = self.queue_source
        self.guard_pub.publish(String(data=json.dumps(status)))

    def _apply_guard_hold(self):
        """Replace the previous SDK target with current feedback, not just silence.

        This is a position-reference hold, NOT a certified stop/unloading command.
        Failed feedback/SDK calls keep the gate closed and are retried.
        """
        try:
            sub = self.robot.subscribe(self.dcss)
            joints = [float(v) for v in sub['outputs'][self.arm_idx]['fb_joint_pos']]
            if len(joints) != 7 or not all(math.isfinite(v) for v in joints):
                raise ValueError('invalid feedback for tactile hold')
            self.robot.clear_set()
            if not self.robot.set_joint_cmd_pose(arm=self.arm, joints=joints):
                raise RuntimeError('feedback hold command rejected')
            self.robot.send_cmd()
        except Exception as exc:
            self.get_logger().error('Tactile hold failed: ' + str(exc), throttle_duration_sec=1.0)
            return
        with self.lock:
            self.cur_joints = joints
            self.cmd_fb_err_strikes = 0
            self.pending_guard_hold = False

    # ---------------- 机械臂连接 ----------------
    def _connect_robot(self):
        if os.environ.get("COOKING_OMI_HARDWARE") != "1":
            raise RuntimeError("Hardware disabled in the cooking workspace")
        if not self.motion_authorized:
            raise RuntimeError('Robot startup requires explicit motion authorization')
        from .sdk04 import load_sdk, Robot04, Kinematics04, Tcp04
        root = self.sdk04_dir or os.environ.get('OMI_SDK04_DIR')
        if not root:
            raise RuntimeError('Set sdk04_dir or OMI_SDK04_DIR to the archived SDK00040800')
        self.robot = Robot04(load_sdk(root))
        if self.xbox_frames:
            self.robot.required_mode = 1 if self.position_jog else 2
        self.robot.allow_targets = not self.qualification_static_test
        self.robot.connect(self.robot_ip)
        self.dcss = object()  # SDK04 owns its feedback buffers; legacy argument is unused.
        self.get_logger().info(f'SDK04 connected: SDK={self.robot.sdk_version}, controller={self.robot.controller_version}')
        self._refresh_startup_feedback()
        self.get_logger().info(f'正在读取 {self.arm} 臂运动学参数，可能需要约 80 秒，请保持机械臂静止')
        self.kine = Kinematics04(self.robot,self.arm_idx)
        self.tk = Tcp04(self.kine)
        # Controller parameter reads may take over a minute. Refresh the anchor pose.
        self._refresh_startup_feedback()
        self._initialize_tcp_and_mode()

    def _refresh_startup_feedback(self):
        first = None
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            try:sub = self.robot.subscribe(self.dcss)
            except (RuntimeError,OSError):
                time.sleep(.01);continue
            selected = sub['states'][self.arm_idx]
            if selected['err_code']:
                raise RuntimeError(f'SDK04 arm has controller error {selected["err_code"]}; clear/diagnose before motion')
            stamp = sub['outputs'][self.arm_idx]['frame_serial']
            if first is not None and stamp != first:
                break
            first = stamp
            time.sleep(.01)
        else:
            raise RuntimeError('SDK04 feedback did not advance before startup')
        self.cur_joints = list(sub['outputs'][self.arm_idx]['fb_joint_pos'])

    def _initialize_tcp_and_mode(self):

        # ---------- TCP 标定 (运动前, 移植 FX_Robot_Kine_CalibrateTcpTool) ----------
        # 计算侧先清 Tool/UserFrame 保证 FK 结果就是法兰位姿 B_T_F (控制器侧 Tool 未动)
        if not self.tk.remove_tool_and_user_frame():
            raise RuntimeError('remove_tool_and_user_frame failed')
        # identity 标定: B_T_TCP = B_T_F, 即 TCP 与法兰重合;
        # measure 模式: 用手量工具尺寸构造 B_T_TCP = B_T_F × F_T_TCP 后标定
        b_t_f = self.kine.fk(self.cur_joints)
        if not b_t_f:
            raise RuntimeError('标定前 FK 失败, 无法获取法兰位姿')
        if self.calib_mode == 'measure':
            f_t_tcp = self.kine.xyzabc_to_mat4x4(self.tool_xyzabc)
            if not f_t_tcp:
                raise RuntimeError(f'tool_xyzabc 无效: {self.tool_xyzabc}')
            b_t_tcp = [[sum(b_t_f[r][k] * f_t_tcp[k][c] for k in range(4))
                        for c in range(4)] for r in range(4)]
        else:
            b_t_tcp = b_t_f
        ok, tool = self.tk.calibrate_tcp_tool(b_t_f, b_t_tcp)
        if not ok:
            raise RuntimeError('calibrate_tcp_tool 标定失败')
        self.get_logger().info(
            f'TCP 标定成功 (mode={self.calib_mode}), F_T_TCP =\n'
            + '\n'.join('  [' + ', '.join(f'{v:9.3f}' for v in row) + ']' for row in tool))

        # 与当前 TCP 标定一致的工具运动学、动力学一起下发到控制器
        reuse = self.xbox_frames
        if reuse and os.environ.get('OMI_XBOX_REUSE_STATE') != '1':
            raise RuntimeError('Xbox 仅允许沿用已配置的右臂状态')
        if reuse:
            self._verify_xbox_state()
        else:
            self._set_tool_dynamic(self.tool_dynamic_params)

        # 记录启动时 TCP 位置锚点 (工作空间包络基准)
        if self.envelope_radius_mm > 0:
            tcp0 = self.kine.fk(self.cur_joints)
            if getattr(self,'position_combo',False):
                # One fixed origin for all walk/return cycles. Restarting the
                # sender or receiver must not give another 50 mm of travel.
                self.combo_home_tcp = self.kine.fk(list(HOME_Q))
                if (not tcp0 or not self.combo_home_tcp or
                        not math.dist([r[3] for r in tcp0[:3]],
                                      [r[3] for r in self.combo_home_tcp[:3]]) < self.envelope_radius_mm-1.):
                    raise RuntimeError('超出常驻回位范围，请先使用独立回位')
                if getattr(self,'manual_height',False):
                    self.segment.set_live_anchor(self.combo_home_tcp)
                    if not cplus_height.in_lane([r[3] for r in tcp0[:3]],self.segment.horizontal):
                        raise RuntimeError('超出手动调高与倒手范围')
                    count = cplus_height.station([r[3] for r in tcp0[:3]],self.segment.horizontal)
                    # Odd half-count marks a non-resumable position. Only lift or return.
                    self.segment.halves = 2*count if count is not None else 1
                tcp0 = self.combo_home_tcp
            if tcp0:
                self.tcp_anchor = [tcp0[r][3] for r in range(3)]
                if getattr(self, 'position_live', False) or getattr(self, 'position_once', False):
                    self.segment.set_live_anchor(tcp0)
                self.get_logger().info(
                    f'工作空间包络启用: TCP 锚点 {[round(v, 1) for v in self.tcp_anchor]} mm, '
                    f'半径 {self.envelope_radius_mm} mm')

        # 进入启动模式 (默认位置跟随)。注意: 必须用 clear_set + set_state +
        # set_vel_acc + send_cmd 显式切状态, set_position_state (SetJointMode)
        # 只设速度/加速度百分比不切状态, 会导致机械臂向控制器内部零位指令运动
        if reuse:
            verified_tool = self._verify_xbox_state()
            if self.position_jog:
                action = '仅接受平掌悬停 01 回位' if getattr(self,'position_home',False) else '仅接受水平点动'
                if getattr(self,'position_combo',False):
                    action = '常驻 C+ 倒手、回位及独立悬空调高，以平掌悬停 01 为中心'
                self.get_logger().info(f"右臂位置跟随，速度 {verified_tool['vel_ratio']}%，"
                                       f"加速度 {verified_tool['acc_ratio']}%，{action}")
            else:
                k, d = verified_tool.get('joint_k', []), verified_tool.get('joint_d', [])
                matched = matches_project(k, d)
                report = self.get_logger().info if matched else self.get_logger().warning
                report(f'右臂沿用控制器 K {k}，D {d}，'
                       f'与项目目标{"一致" if matched else "不一致"}，未写入参数')
            if os.environ.get('WUJI_PAIR_ONLY') == '1':
                # Position mode starts from the verified output, impedance from its equilibrium.
                wrist_jog = os.environ.get('WUJI_WRIST_JOG_ONLY') == '1'
                self.position_start = PositionStart(self.kine.fk) if self.position_jog else None
                ref, j2 = pair_start_reference(self.robot, self.arm_idx, verified_tool,
                                               wrist_jog=wrist_jog,
                                               position_start=self.position_start)
                self.wrist_jog_start = wrist_jog
                if abs(j2)>=.15:
                    self.get_logger().warning(f'J2 静态偏差 {j2:+.5f}°，已检查稳定性，仍须通过联动预检')
                self.cur_joints = list(ref)
                if self.position_jog:
                    old = self.kine.fk(self.position_start.initial)
                    gap = math.dist(self.position_start.origin, [r[3] for r in old[:3]])
                    self.get_logger().info(f'输入回读与实测差 {gap:.3f} mm。已核对 100 帧输出指令与实测，'
                                           '从输出指令起步，未下发指令')
                else:
                    self.get_logger().info('联动增量沿用控制器当前关节目标，未下发指令')
            self.cmd_fb_err_strikes = 0
            self.get_logger().info('已核对右臂工具和控制模式，未写入负载或切换模式')
        elif not self._set_mode(self.start_mode):
            raise RuntimeError(f'进入启动模式 {self.start_mode} 失败')
        if self.start_mode == STATE_PD and hasattr(self.robot, 'enable_pd_diagnostics'):
            returns = self.robot.enable_pd_diagnostics(self.arm_idx)
            self.get_logger().info(f'PD 诊断回传通道 (前馈力矩/PD K/D) 已设置, 返回 {returns}')
        if self.arrival_probe_enabled:
            from .sdk04 import ArrivalProbe
            self.arrival_probe = ArrivalProbe(self.robot, self.arm_idx, csv_path=self.rt_log_path or None)
            self.get_logger().info('指令到达探针已启用 (诊断, 读 RT 中控制器收到的目标)'
                                   + (f'; 1kHz 逐帧记录 -> {self.rt_log_path}' if self.rt_log_path else ''))
        self.get_logger().info(
            f'机械臂连接成功, 当前模式: {self._mode_name(self.start_mode)}')

    def _verify_xbox_state(self):
        expected_mode = STATE_POSITION if self.position_jog else STATE_TORQUE
        if self.arm != 'B' or self.start_mode != expected_mode or self.calib_mode != 'identity':
            raise RuntimeError('需要 B 臂、匹配的控制模式、法兰 TCP')
        tool = self.robot.load_tool(self.arm_idx)
        actual = list(tool['tool_kine']) + list(tool['tool_dyna'])
        expected = [0.] * 6 + list(self.tool_dynamic_params)
        if len(actual) != 16 or not all(math.isclose(a,b,rel_tol=1e-6,abs_tol=1e-8)
                                       for a,b in zip(actual,expected)):
            raise RuntimeError('控制器 TCP 或负载与 Xbox 配置不一致，停止启动')
        sub = self.robot.subscribe(self.dcss)
        state = sub['states'][self.arm_idx]['raw_state']
        raw_mode = 1 if self.position_jog else 2
        if state['cur'] != raw_mode or state['cmd'] != raw_mode or state['err'] != 0:
            raise RuntimeError(f'右臂未处于无故障的{self._mode_name(expected_mode)}模式，回读 {state}')
        if self.position_jog:
            verify_position_ratios(tool)
            if self.robot.native.current_state(1) != 1:
                raise RuntimeError('SDK 未确认右臂位置跟随')
        self.cur_joints = list(sub['outputs'][self.arm_idx]['fb_joint_pos'])
        return tool

    def _set_tool_dynamic(self, dynamic_params):
        """启动时设置工具参数，运动学偏移与当前 TCP 标定保持一致。"""
        kine_params = self.tool_xyzabc if self.calib_mode == 'measure' else [0.0] * 6
        if not self.robot.clear_set():
            raise RuntimeError('设置工具参数前 clear_set 失败')
        if not self.robot.set_tool(
                arm=self.arm, kineParams=kine_params, dynamicParams=dynamic_params):
            raise RuntimeError('set_tool 设置工具参数失败')
        if not self.robot.send_cmd():
            raise RuntimeError('send_cmd 下发工具参数失败')
        self.get_logger().info(f'工具动力学参数已设置: {dynamic_params}')

    # ---------------- 模式控制 ----------------
    @staticmethod
    def _mode_name(state: int) -> str:
        return {STATE_POSITION: '位置跟随',
                STATE_TORQUE: '关节阻抗',
                STATE_PD: 'PD 前馈',
                STATE_CART: '笛卡尔阻抗'}.get(state, f'未知({state})')

    def _set_mode(self, state: int) -> bool:
        """切换机械臂控制模式。state=1 位置跟随; state=3 关节阻抗。

        返回 True 表示已确认进入目标模式。切换前先清空增量队列,
        避免旧模式的指令流串到新模式。
        """
        if self.robot is None or self.dcss is None:
            self.get_logger().error('未连接机械臂, 无法切换模式')
            return False

        with self.lock:
            self.traj_queue = []
            self.have_goal = False

        if state not in (STATE_POSITION, STATE_TORQUE, STATE_PD, STATE_CART):
            self.get_logger().error(f'不支持的模式 {state}, 仅支持 1 (位置跟随) / 3 (关节阻抗) / 4 (PD 前馈) / 5 (笛卡尔阻抗)')
            return False
        # SDK04 切换接口自带速度/加速度与 K/D 参数, 返回 0 且回读模式一致才算成功
        extra = {}
        if state == STATE_PD:
            cycle = 1000. / self.ctrl_rate
            if abs(cycle - round(cycle)) > 1e-9 or round(cycle) < 1:
                self.get_logger().error(f'PD 模式需要整数毫秒的指令周期, ctrl_rate={self.ctrl_rate} 给出 {cycle} ms')
                return False
            extra = dict(pd_cycle_ms=int(round(cycle)), pd_vel_acc_pct=self.pd_vel_acc_pct)
        elif state == STATE_CART:
            extra = dict(cart=dict(k=self.cart_k, d=self.cart_d, ref_type=1 if self.cart_ref == 'base' else 2,
                                   vel_acc_pct=self.cart_vel_acc_pct))
        if not self.robot.switch_mode(self.arm,state,self.imp_k,self.imp_d,self.imp_vel_acc_pct,**extra):
            self.get_logger().error(f'SDK04 mode switch failed: {self.robot.last_return}')
            return False

        # 回读确认
        sub = self.robot.subscribe(self.dcss)
        if sub is None:
            self.get_logger().error('切换模式后订阅失败, 无法确认状态')
            return False
        st = sub['states'][self.arm_idx]
        if st['cur_state'] != state:
            self.get_logger().error(
                f'未能进入 {self._mode_name(state)} (cur_state={st["cur_state"]}, '
                f'cmd_state={st["cmd_state"]}, err={st["err_code"]})')
            return False

        # 模式切换后以当前反馈为新的指令迭代起点, 防止从旧起点跳变
        self.cur_joints = list(sub['outputs'][self.arm_idx]['fb_joint_pos'])
        self.cmd_fb_err_strikes = 0
        self.get_logger().info(f'已切换到 {self._mode_name(state)} (state={state})')
        return True

    def hil_finish(self, status, *, accepted, diagnostics=None):
        """Report terminal command outcome; SDK delivery is not measured completion."""
        pending, self.hil_pending = getattr(self, 'hil_pending', None), None
        if pending:
            self.hil_receipt_pub.publish(String(data=json.dumps(dict(pending, status=status,
                accepted=accepted, finished=True, velocity_hold_continues=(status == 'velocity_window_sent'),
                timestamp_ns=self.get_clock().now().nanoseconds,
                **({'diagnostics': diagnostics} if diagnostics is not None else {})))))

    def _inactive_channel_zero(self, msg, *, manual):
        """Untagged stop cancels only its channel; tagged zero is an explicit selected action."""
        if self.feedback_fault is not None:return False
        if msg.layout.dim and msg.layout.dim[0].label.startswith('hil:'):
            return False
        return (self.robot is not None and self.kine is not None and
                self.queue_source != ('manual' if manual else 'policy') and
                msg.data is not None and len(msg.data) == 6 and
                all(math.isfinite(float(v)) and float(v) == 0.0 for v in msg.data))

    def hil_delta_callback(self, msg, *, manual=False):
        """Optional tagged HIL receipt: queue acceptance, not measured execution."""
        dims = msg.layout.dim
        command_id = dims[0].label if dims and dims[0].label.startswith('hil:') else None
        # Additive recording provenance only; never changes the selected motion.
        with self.lock:
            accepted_reference = list(self.cur_joints)
        result = None
        if getattr(self, 'hil_pending', None) and not self._inactive_channel_zero(msg, manual=manual):
            self.hil_finish('queue_cancelled' if not command_id and not any(msg.data) else 'queue_replaced',
                            accepted=not command_id and not any(msg.data))
        try:
            if not command_id or (self.delta_frame == 'base' and self.arm == 'A'):
                result = self._delta_callback(msg, manual=True) if manual else self.delta_callback(msg)
        finally:
            if command_id:
                if result and result.get('reference_joint_deg') is not None:accepted_reference=result['reference_joint_deg']
                receipt = dict(command_id=command_id, accepted=bool(result and result['accepted']),
                               status='queue_accepted' if result and result['accepted'] else 'rejected_or_modified',
                               wire_action=list(msg.data), delta_frame=self.delta_frame, arm=self.arm,
                               timestamp_ns=self.get_clock().now().nanoseconds,
                               execution_confirmed=False, finished=not bool(result and result["accepted"]),
                               control_mode='velocity_hold',
                               action_source='human' if manual else 'policy',
                               reference_joint_deg=accepted_reference,
                               reference_pose_model='receiver_reference_joints_before_acceptance',
                               tool_xyzabc=list(self.tool_xyzabc),
                               nominal_duration_s=1.0 / (self.manual_command_rate if manual else self.policy_command_rate),
                               velocity_hold_continues=bool(result and result['accepted'] and self.have_goal))
                if receipt["accepted"] and not self.have_goal:
                    receipt.update(status="velocity_zero_stopped", finished=True)
                elif receipt["accepted"]:
                    self.hil_pending = receipt
                self.hil_receipt_pub.publish(String(data=json.dumps(receipt)))

    # ---------------- 增量回调 (10Hz) ----------------
    def delta_callback(self, msg: Float64MultiArray):
        return self._delta_callback(msg, manual=False)

    def manual_delta_callback(self, msg: Float64MultiArray):
        if getattr(self,'motion_diagnostics',False):
            self.motion_diag_rx += 1
            self.motion_diag_nonzero += int(any(msg.data))
            self.motion_diag_last_input = list(msg.data)
        dims = msg.layout.dim
        if dims and dims[0].label.startswith('hil:'):
            return self.hil_delta_callback(msg, manual=True)
        if self._inactive_channel_zero(msg, manual=True):
            return dict(accepted=True, ignored_stop=True)
        if (getattr(self, 'hil_pending', None) and self.hil_pending.get('action_source') == 'human'
                and len(msg.data) == 6 and not any(msg.data)):
            self.hil_finish('queue_cancelled', accepted=True)
        self.hil_finish("external_manual_takeover", accepted=False)
        return self._delta_callback(msg, manual=True)

    def _accept_segment(self, label, data):
        now = time.monotonic_ns()
        if not getattr(self,'position_combo',False):
            return self.segment.accept(label,data,now)
        if getattr(self,'manual_height',False):
            selected = cplus_control.route_manual(self.segment,label,data,now,self.combo_home_tcp)
        else:
            selected = cplus_control.route(self.segment,label,data,now,self.cur_joints,self.combo_home_tcp)
        if selected is None:
            return False
        self.segment = selected
        return True

    def _delta_callback(self, msg: Float64MultiArray, *, manual):
        if getattr(self, 'position_jog', False):
            d = msg.data
            fast = getattr(self, 'position_fast', False)
            segment = getattr(self, 'segment', None)
            label = POSITION_FAST_LABEL if fast else POSITION_LABEL
            limit = (CM_SPEED if segment else POSITION_FAST_SPEED if fast else 1.) / 10.
            vertical = (getattr(self,'position_combo',False) and segment is not None
                        and len(msg.layout.dim)==1
                        and msg.layout.dim[0].label.startswith(cplus_control.HEIGHT))
            if not (manual and len(msg.layout.dim) == 1
                    and d is not None and len(d) == 6
                    and not any(d[i] for i in ((0,2,3,4,5) if vertical else (1,3,4,5)))
                    and math.hypot(d[0], d[2]) <= limit + 1e-9
                    and (self._accept_segment(msg.layout.dim[0].label, d)
                         if segment else msg.layout.dim[0].label == label)):
                with self.lock:
                    self._stop_manual_motion()
                return dict(accepted=False, reason='position_jog_only')
        if msg.data is None or len(msg.data) != 6:
            if manual:
                with self.lock:
                    self._stop_manual_motion()
            else:
                with self.lock:
                    self._stop_policy_motion()
            self.get_logger().warn('增量数据长度应为 6', throttle_duration_sec=1.0)
            return

        if not all(math.isfinite(float(v)) for v in msg.data):
            if manual:
                with self.lock:
                    self._stop_manual_motion()
            else:
                with self.lock:
                    self._stop_policy_motion()
            self.get_logger().warn('拒绝非有限增量')
            return

        if self.qualification_static_test and any(msg.data):
            return dict(accepted=False,reason='static_qualification_nonzero_motion_disabled')

        if self.kine is None or self.robot is None:
            self.get_logger().warn('未连接机械臂 (connect_on_start:=false), 丢弃增量',
                                   throttle_duration_sec=5.0)
            return

        try:self._check_controller_state()
        except (RuntimeError,OSError) as exc:
            self._latch_feedback_fault(str(exc))
            return dict(accepted=False,reason='controller_not_ready')
        recovered=self._rearm_feedback_with_neutral(msg,manual)
        if recovered is not None:return recovered

        with self.lock:
            if self._inactive_channel_zero(msg, manual=manual):
                return dict(accepted=True, ignored_stop=True)
            if manual:
                if getattr(self, 'xbox_frames', False):
                    label = msg.layout.dim[0].label if msg.layout.dim else ''
                    if label.startswith(('xbox:z5:', 'xbox:walk:')):
                        running = self.have_goal and self.queue_source=='manual'
                        if (self.arm != 'B' or os.environ.get('WUJI_PAIR_ONLY')=='1'
                                or not self.z_step.accept(label,msg.data,self.ctrl_rate,running)):
                            self._stop_manual_motion()
                            return dict(accepted=False,reason='inactive_z_step')
                        self.manual_frame = FRAME_BASE
                        self.traj_queue = []
                        self.queue_source = 'manual'
                        self.queue_is_retreat = False
                        self.pending_guard_hold = False
                        self.policy_velocity = self.manual_velocity = [0.0]*6
                        self.last_manual_time = time.monotonic()
                        self.have_goal = True
                        self._check_tactile_guard()
                        return dict(accepted=True)
                    if getattr(self,'z_step',None):
                        self.z_step.cancel()
                    if not getattr(self, 'position_jog', False) and label not in ('xbox:flange', 'xbox:body', 'xbox:base'):
                        self._stop_manual_motion()
                        return dict(accepted=False, reason='missing_xbox_frame')
                    frame = FRAME_TCP if label == 'xbox:flange' else FRAME_BASE
                    if frame != self.manual_frame and self.have_goal and any(msg.data):
                        self._stop_manual_motion()
                        return dict(accepted=False, reason='neutral_required')
                    self.manual_frame = frame
                velocity = [float(v) * self.manual_command_rate for v in msg.data]
                if not all(math.isfinite(v) for v in velocity):
                    self._stop_manual_motion()
                    self.get_logger().warn('拒绝非有限手柄速度')
                    return
                # Trusted human input replaces policy motion and any pending policy hold.
                self.traj_queue = []
                self.queue_source = 'manual'
                self.queue_is_retreat = False
                self.pending_guard_hold = False
                self.policy_velocity = [0.0] * 6
                self.manual_velocity = velocity
                self.last_manual_time = time.monotonic()
                # With smoothing, a zero command still decelerates through the control loop.
                self.have_goal = any(velocity) or (self.manual_smoothing_s > 0 and any(self.manual_velocity_smoothed))
                self._check_tactile_guard()
                # Zero stops generating new targets. It does not replace the
                # last SDK position target or prove that physical motion stopped.
                return dict(accepted=True)
            else:
                self._check_tactile_guard()
                action, reason = self.tactile_guard.filter_action(msg.data, time.monotonic())
            if action is None or self.pending_guard_hold:
                if self.queue_source == 'manual':
                    # A blocked model command must not interrupt human control.
                    return
                # A rejected command must never leave a previous retreat running.
                had_goal = self.have_goal
                self.traj_queue = []
                self.have_goal = False
                self.queue_is_retreat = False
                if had_goal:
                    self.pending_guard_hold = True
                self.get_logger().warn('Tactile action blocked: ' + reason, throttle_duration_sec=1.0)
                return
            hil_modified = list(action) != list(msg.data)
            if hil_modified and any(d.label.startswith('hil:') for d in msg.layout.dim):
                self._stop_policy_motion()
                return None
            velocity = [float(v) * self.policy_command_rate for v in action]
            if reason == 'retreat_only':
                velocity[0] = max(velocity[0], -self.tactile_retreat_speed_mm_s)
            if not all(math.isfinite(v) for v in velocity):
                self._stop_policy_motion()
                self.get_logger().warn('拒绝非有限策略速度')
                return None
            self.manual_velocity = [0.0] * 6
            self.manual_velocity_smoothed = [0.0] * 6
            self.policy_velocity = velocity
            self.last_policy_time = time.monotonic()
            self.last_delta_time = self.get_clock().now()
            self.traj_queue = []
            self.have_goal = any(velocity)
            self.queue_is_retreat = reason == 'retreat_only'
            self.queue_source = 'policy'
            return dict(accepted=not hil_modified)

    def qualification_feedback_callback(self,request,response):
        if not self.qualification_static_test or self.robot is None or getattr(self.robot,'allow_targets',True):
            response.success=False;response.message='Static qualification receiver connection required'
            return response
        self.robot.qualification_feedback_unavailable=bool(request.data)
        if request.data:self._latch_feedback_fault('Intentional SDK adapter feedback suppression for static qualification')
        # Restoring feedback never clears the fault latch; a new manual neutral
        # must do that through the ordinary recovery path.
        response.success=True
        response.message='Feedback suppressed; native link unchanged' if request.data else 'Feedback restored; new manual neutral still required'
        return response

    def _check_controller_state(self):
        # The real SDK04 adapter always supplies this check; disconnected test
        # doubles may implement only the command path they exercise.
        if self.robot is not None and hasattr(self.robot,'require_motion_ready'):
            self.robot.require_motion_ready(self.arm_idx)

    def _latch_feedback_fault(self,reason):
        """Clear both channels without issuing a new SDK target or reconnecting."""
        with self.lock:
            first=self.feedback_fault is None
            if first:self.feedback_fault_generation+=1
            self.feedback_fault=dict(reason=reason,generation=self.feedback_fault_generation,
                since_ns=self.get_clock().now().nanoseconds if first else self.feedback_fault['since_ns'],
                needs_manual_neutral=True)
            self.traj_queue=[];self.have_goal=False;self.queue_is_retreat=False
            self.manual_velocity=[0.]*6;self.manual_velocity_smoothed=[0.]*6;self.policy_velocity=[0.]*6
            self.pending_guard_hold=False
            self.hil_finish('receiver_feedback_fault',accepted=False,diagnostics=self.feedback_fault)
        self.get_logger().error('SDK_FEEDBACK_FAULT: '+reason+'; motion cleared, release manual enable before resuming',throttle_duration_sec=1.)

    def _rearm_feedback_with_neutral(self,msg,manual):
        """Fresh feedback + a NEW manual zero can reanchor; policy cannot rearm."""
        if self.feedback_fault is None:return None
        if getattr(self, 'position_jog', False):
            return dict(accepted=False,reason='position_restart_required')
        if not manual or any(float(v) for v in msg.data):return dict(accepted=False,reason='feedback_fault_requires_manual_neutral')
        try:
            self._check_controller_state()
            sub=self.robot.subscribe(self.dcss)
            q=[float(v) for v in sub['outputs'][self.arm_idx]['fb_joint_pos']]
            if len(q)!=7 or not all(math.isfinite(v) for v in q):raise RuntimeError('invalid feedback for rearm')
            states=sub.get('states') or []
            if states and states[self.arm_idx].get('err_code'):raise RuntimeError('controller error during feedback recovery')
        except (RuntimeError,OSError,TypeError,KeyError) as exc:
            self._latch_feedback_fault(str(exc));return dict(accepted=False,reason='feedback_unavailable')
        with self.lock:
            self.cur_joints=q;self.cmd_fb_err_strikes=0;self.feedback_fault=None
            self.queue_source='manual';self.last_manual_time=time.monotonic()
        return dict(accepted=True,reference_joint_deg=q,feedback_rearmed=True)

    def _stop_policy_motion(self):
        """Called with self.lock held; never cancel a trusted manual command."""
        if self.queue_source == 'policy':
            self.policy_velocity = [0.0] * 6
            self.traj_queue = []
            self.have_goal = False
            self.queue_is_retreat = False
            self.hil_finish('invalid_policy_input', accepted=False)

    def _stop_manual_motion(self):
        """Called with self.lock held; invalid manual input must not retain speed."""
        if getattr(self, 'segment', None):
            self.segment.closed = True
        if self.queue_source == 'manual':
            self.manual_velocity = [0.0] * 6
            self.manual_velocity_smoothed = [0.0] * 6
            self.policy_velocity = [0.0] * 6
            self.traj_queue = []
            self.have_goal = False
            self.queue_is_retreat = False

    # ---------------- 200Hz 控制循环 ----------------
    @feedback_protected
    def ctrl_loop(self):
        if getattr(self,'motion_diagnostics',False):self.motion_diag_ticks += 1
        self._check_controller_state()
        if self.qualification_static_test:return
        if self.feedback_fault is not None:return
        if self.robot is None:
            return

        with self.lock:
            self._check_tactile_guard()
            needs_hold = self.pending_guard_hold
        if needs_hold:
            self._apply_guard_hold()
            return

        with self.lock:
            manual = self.queue_source == 'manual'
            if not self.have_goal:
                return

            # 两个输入通道均采用单调时钟断流监护。
            since = time.monotonic() - (self.last_manual_time if manual else self.last_policy_time)
            timeout = self.manual_timeout if manual else self.delta_timeout
            if since >= timeout:
                if getattr(self, 'segment', None):
                    self.segment.closed = True
                self.hil_finish('receiver_timeout', accepted=False)
                self.traj_queue = []
                self.have_goal = False
                self.manual_velocity = [0.0] * 6
                self.manual_velocity_smoothed = [0.0] * 6
                self.policy_velocity = [0.0] * 6
                self.get_logger().warn(
                    f'控制输入超时 {since:.2f}s >= {timeout}s, 停止下发指令',
                    throttle_duration_sec=5.0)
                return

            startup = getattr(self, 'position_start', None)
            if startup is not None and not startup.confirmed:
                if not startup.observe(self.robot.load_feedback(self.arm_idx), time.monotonic()):
                    return
            # 每周期只计算一个子增量, 本点下发后才会计算下一点。
            if manual:
                velocity = self.manual_velocity
                if self.manual_smoothing_s > 0:
                    alpha = 1. - math.exp(-1. / (self.ctrl_rate * self.manual_smoothing_s))
                    velocity = [s + alpha * (v - s) for s, v in zip(self.manual_velocity_smoothed, self.manual_velocity)]
                    if not any(self.manual_velocity) and max(map(abs, velocity)) < 1e-3:
                        self.manual_velocity_smoothed = [0.0] * 6
                        self.have_goal = False
                        return
                    self.manual_velocity_smoothed = velocity
                # Fixed nominal dt: scheduler delays never produce enlarged catch-up steps.
                sub_t = [v / self.ctrl_rate for v in velocity[:3]]
                sub_r = [v / self.ctrl_rate for v in velocity[3:]]
            else:
                sub_t = [v / self.ctrl_rate for v in self.policy_velocity[:3]]
                sub_r = [v / self.ctrl_rate for v in self.policy_velocity[3:]]
            step = getattr(self,'z_step',None) if manual else None
            step_tag = step.tag if step and step.left else None
            if step_tag:
                if step.origin is None:
                    step.origin = list(self.cur_joints)
                # Absolute interpolation from a fixed reference avoids adding IK rounding 200 times.
                sub_t = step.translation()
                sub_r = [0.]*3
            q_ref = list(self.cur_joints)
            segment = getattr(self, 'segment', None)
            if segment:
                current = self.robot.load_feedback(self.arm_idx)
                fk_ref, fk_actual = self.kine.fk(q_ref), self.kine.fk(current['q_deg'])
                if not fk_ref or not fk_actual:
                    raise RuntimeError('位置点动 FK 无效')
                ref_xyz = [r[3] for r in fk_ref[:3]]
                actual_xyz = [r[3] for r in fk_actual[:3]]
            if isinstance(segment, PositionHome):
                cmd = segment.candidate(q_ref, current['q_deg'], ref_xyz, actual_xyz,
                                        current['rt_frame'], time.monotonic_ns())
                if cmd is None:
                    return
                ok, tgt_mat = True, None
            else:
                if segment:
                    sub_t = segment.delta(ref_xyz, actual_xyz, current['rt_frame'],
                                          math.hypot(*velocity[:3]), time.monotonic_ns())
                    if sub_t is None:
                        return
                ok, cmd, tgt_mat = self.tk.solve_tcp_delta_ik(
                    step.origin if step_tag else q_ref, list(sub_t), list(sub_r),
                    self.manual_frame if manual and getattr(self, 'xbox_frames', False) else self.frame)
            if not ok:
                self.hil_finish('ik_failed', accepted=False)
                self.traj_queue = []
                self.have_goal = False
                self.manual_velocity = [0.0] * 6
                self.manual_velocity_smoothed = [0.0] * 6
                self.policy_velocity = [0.0] * 6
                self.queue_is_retreat = False
                self.get_logger().warn(
                    '子增量 IK 失败, 停止剩余增量'
                    + (f', 诊断目标矩阵: {tgt_mat}' if tgt_mat else ''),
                    throttle_duration_sec=1.0)
                return

            # 每步相对最近已下发指令限幅。
            for j in range(7):
                d = cmd[j] - q_ref[j]
                if abs(d) > self.max_step_deg:
                    if getattr(self, 'hil_pending', None):
                        self.hil_finish('joint_clamp', accepted=False)
                        self.traj_queue = []
                        self.have_goal = False
                        self.manual_velocity = [0.0] * 6
                        self.manual_velocity_smoothed = [0.0] * 6
                        self.policy_velocity = [0.0] * 6
                        return
                    cmd[j] = q_ref[j] + math.copysign(self.max_step_deg, d)

            # 每个点位下发前检查包络, 超界点及后续子增量都不下发。
            if self.tcp_anchor is not None:
                t_end = self.kine.fk(cmd)
                if segment and not t_end:
                    raise RuntimeError('位置点动目标 FK 无效')
                if t_end:
                    p = [t_end[r][3] for r in range(3)]
                    dist = math.sqrt(sum(
                        (p[i] - self.tcp_anchor[i]) ** 2 for i in range(3)))
                    if dist > self.envelope_radius_mm:
                        if isinstance(segment, PositionHome):
                            raise RuntimeError('回位目标超出启动包络')
                        self.hil_finish('envelope_rejected', accepted=False)
                        self.traj_queue = []
                        self.have_goal = False
                        self.manual_velocity = [0.0] * 6
                        self.manual_velocity_smoothed = [0.0] * 6
                        self.policy_velocity = [0.0] * 6
                        self.queue_is_retreat = False
                        self.get_logger().warn(
                            f'TCP 目标距启动锚点 {dist:.1f} mm 超出包络 '
                            f'{self.envelope_radius_mm} mm, 停止剩余增量',
                            throttle_duration_sec=1.0)
                        return

            fb = None
            sub = None
            if self.dcss is not None:
                sub = self.robot.subscribe(self.dcss)
                if sub is not None:
                    fb = sub['outputs'][self.arm_idx]['fb_joint_pos']

        # SDK 调用放锁外, 避免阻塞回调线程。
        # 与实机验证过的 verify_tcp_force_impedance.py 完全同款三件套:
        # clear_set → set_joint_cmd_pose (关节跟踪指令) → send_cmd。
        # 缺 clear_set/send_cmd 包裹时指令可能不生效 (2025-03 实测症状:
        # IK 在跑、指令在发, 机械臂不动, 指令-反馈偏差持续增大)
        clear_result = self.robot.clear_set()
        sent = self._compensate(cmd)
        if segment:
            if self.tcp_anchor is None or max(abs(c-q) for c,q in zip(sent,q_ref)) > .05:
                raise RuntimeError('位置点动包络或关节增量异常')
            if not segment.allowed(ref_xyz, actual_xyz, p, time.monotonic_ns()):
                return
        if startup is not None and not startup.confirmed:
            startup.first_target(sent, time.monotonic())
        sdk_result = self.robot.set_joint_cmd_pose(arm=self.arm, joints=[float(v) for v in sent])
        if getattr(self, 'motion_diagnostics', False):
            # Impedance mode does not smooth targets on the controller: send timing is the smoothness.
            self.command_send_times.append(time.monotonic())
        if not sdk_result:
            if isinstance(segment, PositionHome):
                raise RuntimeError('SDK 拒绝回位目标，取消剩余回位')
            state = ((sub or {}).get('states') or [])
            output = ((sub or {}).get('outputs') or [])
            details = dict(sdk_call='set_joint_cmd_pose', sdk_return=sdk_result,
                clear_set_return=clear_result, arm=self.arm, queue_source=self.queue_source,
                target_joint_deg=[float(v) for v in cmd], reference_joint_deg=[float(v) for v in q_ref],
                feedback_joint_deg=fb,
                max_target_feedback_error_deg=max(abs(c-f) for c, f in zip(cmd, fb)) if fb is not None and len(fb) == 7 else None,
                controller_state=state[self.arm_idx] if len(state) > self.arm_idx else None,
                feedback_frame_serial=output[self.arm_idx].get('frame_serial') if len(output) > self.arm_idx else None,
                feedback_command_joint_deg=output[self.arm_idx].get('fb_joint_cmd') if len(output) > self.arm_idx else None,
                ctrl_rate_hz=self.ctrl_rate, sub_translation_mm=list(sub_t), sub_abc_deg=list(sub_r),
                command_id=(getattr(self, 'hil_pending', None) or {}).get('command_id'))
            self.hil_finish('sdk_rejected', accepted=False, diagnostics=details)
            self.get_logger().error('SDK_REJECTED: '+json.dumps(details, default=str))
            with self.lock:
                self.traj_queue = []
                self.have_goal = False
                self.manual_velocity = [0.0] * 6
                self.manual_velocity_smoothed = [0.0] * 6
                self.policy_velocity = [0.0] * 6
                self.queue_is_retreat = False
            return
        sent_ok = self.robot.send_cmd()
        if isinstance(segment, PositionHome):
            if not sent_ok:
                raise RuntimeError('回位目标发送失败')
            segment.commit()
        elif segment:
            segment.travel += math.hypot(*sub_t)

        stop = False
        with self.lock:
            if step_tag and step.tag == step_tag and step.left == 0:
                step.done = step_tag
                self._stop_manual_motion()
                self.get_logger().info(f'基座 Z {step.mm:+g} mm 参考步距已发送')
            self.cur_joints = cmd  # 下一条增量的 FK/IK 从本指令值继续

            # 指令-反馈偏差监护: 任一关节指令与反馈偏差过大且持续, 立即停发。
            # 防止标定/IK 参考错误时机械臂被带向错误位形
            if fb is not None and len(fb) == 7:
                err = max(abs(c - f) for c, f in zip(cmd, fb))
                if err > MAX_CMD_FB_ERR_DEG:
                    self.cmd_fb_err_strikes += 1
                    if self.cmd_fb_err_strikes >= CMD_FB_ERR_STRIKES:
                        self.get_logger().error(
                            f'指令-反馈偏差 {err:.1f}° > {MAX_CMD_FB_ERR_DEG}° '
                            f'连续 {self.cmd_fb_err_strikes} 次, 停止下发指令! '
                            '请检查 arm 参数 (A/B) 与急停')
                        self.traj_queue = []
                        self.have_goal = False
                        self.manual_velocity = [0.0] * 6
                        self.manual_velocity_smoothed = [0.0] * 6
                        self.policy_velocity = [0.0] * 6
                        stop = True
                else:
                    self.cmd_fb_err_strikes = 0
        # 停发后不再调用 SDK (锁外执行, 此处只是跳过后续周期下发)
        if stop:
            self.hil_finish('feedback_error', accepted=False)
            return
        if getattr(self, 'hil_pending', None):
            last_time = self.last_manual_time if manual else self.last_policy_time
            rate = self.manual_command_rate if manual else self.policy_command_rate
            if time.monotonic() - last_time >= 1.0 / rate:
                self.hil_finish('velocity_window_sent', accepted=True)

    def _compensate(self, cmd):
        """IK target -> sent target with joint bias/friction compensation (impedance/PD only)."""
        if self.start_mode not in (STATE_TORQUE, STATE_PD) or not any(self.comp_bias + self.comp_friction):
            return list(cmd)
        if self.comp_extreme is None:
            self.comp_extreme = list(cmd)
        alpha = 1. - math.exp(-1. / (self.ctrl_rate * self.comp_tau))
        out = []
        for j, x in enumerate(cmd):
            # direction of commanded motion: flips once the target has gone deadband back from its last turning point
            if x > self.comp_extreme[j] + self.comp_deadband and self.comp_direction[j] <= 0:
                self.comp_direction[j], self.comp_extreme[j] = 1.0, x
            elif x < self.comp_extreme[j] - self.comp_deadband and self.comp_direction[j] >= 0:
                self.comp_direction[j], self.comp_extreme[j] = -1.0, x
            elif self.comp_direction[j] > 0:
                self.comp_extreme[j] = max(self.comp_extreme[j], x)
            elif self.comp_direction[j] < 0:
                self.comp_extreme[j] = min(self.comp_extreme[j], x)
            # at rest the spring sits at -ext/K from the target; send the target that far ahead
            want = -(self.comp_bias[j] + self.comp_friction[j] * self.comp_direction[j]) / max(self.imp_k[j], 1e-6)
            want = max(-self.comp_max, min(self.comp_max, want))
            self.comp_offset[j] += alpha * (want - self.comp_offset[j])
            out.append(float(x) + self.comp_offset[j])
        return out

    def motion_diagnostics_tick(self):
        if self.robot is None or not hasattr(self.robot,'diagnostics'):return
        counters=(self.motion_diag_rx,self.robot.command_attempts)
        if counters==self.motion_diag_last_printed:return
        self.motion_diag_last_printed=counters
        try:
            detail=self.robot.diagnostics(self.arm)
            times = list(self.command_send_times)
            self.command_send_times.clear()
            if len(times) > 2:
                gaps = sorted((b - a) * 1000 for a, b in zip(times, times[1:]))
                detail['command_interval_ms'] = dict(n=len(gaps), p50=round(gaps[len(gaps) // 2], 2),
                    p99=round(gaps[int(len(gaps) * .99)], 2), max=round(gaps[-1], 2),
                    over_2x=sum(g > 2000 / self.ctrl_rate for g in gaps))
            if self.arrival_probe is not None:
                detail['controller_arrival_frames'] = self.arrival_probe.stats()
            detail.update(manual_messages=self.motion_diag_rx,nonzero_manual_messages=self.motion_diag_nonzero,
                ctrl_ticks=self.motion_diag_ticks,last_input=self.motion_diag_last_input,
                have_goal=self.have_goal,queue_source=self.queue_source)
            self.get_logger().info('SDK04_MOTION: '+json.dumps(detail))
        except Exception as exc:
            self.get_logger().error('SDK04_MOTION_DIAGNOSTICS_FAILED: '+repr(exc))

    # ---------------- 关节状态发布 ----------------
    @feedback_protected
    def publish_joint_state(self):
        if self.robot is None or self.dcss is None:
            return
        sub = self.robot.subscribe(self.dcss)
        if sub is None:
            return
        out = sub['outputs'][self.arm_idx]
        # marvin_msgs/Jointfeedback: 固定 14 维 (L1~L7, R1~R7),
        # 本节点只控制一条臂, 另一条臂的 7 维填 0。
        # SDK 反馈角度/角速度单位为度, 这里转换为弧度发布
        msg = Jointfeedback()
        msg.header.stamp = self.get_clock().now().to_msg()
        pos = [0.0] * 14
        vel = [0.0] * 14
        eff = [0.0] * 14
        base = 0 if self.arm == 'A' else 7
        pos[base:base + 7] = [math.radians(float(v)) for v in out['fb_joint_pos']]
        vel[base:base + 7] = [math.radians(float(v)) for v in out['fb_joint_vel']]
        eff[base:base + 7] = [float(v) for v in out['fb_joint_sToq']]
        msg.positions = pos
        msg.velocities = vel
        msg.efforts = eff
        self.js_pub.publish(msg)

    @staticmethod
    def _mat_to_quat(m):
        """4x4 位姿矩阵的旋转部分 -> 四元数 (x, y, z, w)。"""
        tr = m[0][0] + m[1][1] + m[2][2]
        if tr > 0:
            s = math.sqrt(tr + 1.0) * 2
            w = 0.25 * s
            x = (m[2][1] - m[1][2]) / s
            y = (m[0][2] - m[2][0]) / s
            z = (m[1][0] - m[0][1]) / s
        elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
            s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
            w = (m[2][1] - m[1][2]) / s
            x = 0.25 * s
            y = (m[0][1] + m[1][0]) / s
            z = (m[0][2] + m[2][0]) / s
        elif m[1][1] > m[2][2]:
            s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
            w = (m[0][2] - m[2][0]) / s
            x = (m[0][1] + m[1][0]) / s
            y = 0.25 * s
            z = (m[1][2] + m[2][1]) / s
        else:
            s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
            w = (m[1][0] - m[0][1]) / s
            x = (m[0][2] + m[2][0]) / s
            y = (m[1][2] + m[2][1]) / s
            z = 0.25 * s
        return x, y, z, w

    def _publish_root_mount_tf(self):
        """发布 base_link -> 臂基的静态安装 TF（左臂 Y 为修正值）。

        URDF 根连杆 ZJ_Robot_link 即 base_link, J1 安装原点给出根坐标系到臂基:
          Arm_L1_Joint: xyz(0, 0.0260, 1.121) rpy(-90°, 0, 0)   (arm=A, Y 修正值)
          Arm_R1_Joint: xyz(0, -0.2005, 1.121) rpy(+90°, 0, 0)  (arm=B)
        rpy(-90°,0,0) 的四元数为 (x=-√2/2, w=√2/2), (+90°,0,0) 取反号。
        publish_root_tf='none' 时不发布 (由外部 static_transform_publisher 提供)。
        """
        if str(self.get_parameter('publish_root_tf').value).lower() != 'urdf':
            return
        if self.arm == 'A':
            x, y, z = 0.0, 0.0260, 1.121
            qx, qw = -math.sqrt(2.0) / 2.0, math.sqrt(2.0) / 2.0
        else:
            x, y, z = 0.0, -0.2005, 1.121
            qx, qw = math.sqrt(2.0) / 2.0, math.sqrt(2.0) / 2.0
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.root_frame
        t.child_frame_id = self.arm_base_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation.x = qx
        t.transform.rotation.w = qw
        self.tf_static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.tf_static_broadcaster.sendTransform(t)
        self.get_logger().info(
            f'静态安装 TF 已发布: {self.root_frame} -> {self.arm_base_frame} '
            f'xyz=({x}, {y}, {z}) rpy=(±90°, 0, 0) (左臂 Y 为修正值)')

    def _root_mount_matrix(self):
        """base_link -> 臂基的固定安装变换 (4x4, m)。
        旋转及高度基于 Stand URDF J1；左臂 Y 为修正值。根连杆 ZJ_Robot_link 即 base_link:
          Arm_L1_Joint: xyz(0, 0.0260, 1.121) rpy(-90°, 0, 0)   (arm=A, Y 修正值)
          Arm_R1_Joint: xyz(0, -0.2005, 1.121) rpy(+90°, 0, 0)
        URDF 手臂 4 关节等连杆系定义不采用, 仅用此根安装变换; 臂内正运动学
        一律以 SDK FK 为准。
        """
        if self.arm == 'A':
            return [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0260],
                [0.0, -1.0, 0.0, 1.121],
                [0.0, 0.0, 0.0, 1.0],
            ]
        return [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, -1.0, -0.2005],
            [0.0, 1.0, 0.0, 1.121],
            [0.0, 0.0, 0.0, 1.0],
        ]

    def _transform_to_root(self, pose):
        """把臂基坐标系下的 SDK TCP 位姿矩阵变换到 base_link (机器人根坐标系)。

        位姿按 root_mount × pose 复合 (root_mount = URDF J1 安装变换,
        base_link -> 臂基, 程序内固定值, 不查 TF)。FK 平移为 mm, 输出转 m。
        返回 (位姿矩阵[平移 m], frame_id)。
        """
        m = self.root_mount
        # FK 平移是 mm, 先转 m 再复合
        p = [pose[i][3] / 1000.0 for i in range(3)]
        out = [[0.0] * 4 for _ in range(4)]
        for r_i in range(3):
            for c in range(3):
                out[r_i][c] = sum(m[r_i][k] * pose[k][c] for k in range(3))
            out[r_i][3] = (m[r_i][0] * p[0] + m[r_i][1] * p[1]
                           + m[r_i][2] * p[2]) + m[r_i][3]
        out[3][3] = 1.0
        return out, self.root_frame

    def home_poses_callback(self, request, response):
        return self._home_poses(self.home_joints_deg, response)

    def alternate_home_poses_callback(self, request, response):
        return self._home_poses(self.alternate_home_joints_deg, response)

    def _home_poses(self, joints_deg, response):
        """Read-only current/target TCP FK, sharing eef_left's calibrated kine.

        Return SDK BASE matrices in meters; BASE increments avoid root mounting
        offsets and gamepad installation presets. SDK joint inputs use degrees.
        """
        try:
            if self.arm != 'A' or self.robot is None or self.kine is None or self.dcss is None:
                raise ValueError('需要已连接的左臂 A')
            if self.delta_frame != 'base':
                raise ValueError('返回需要 BASE 话题控制模式')
            sub = self.robot.subscribe(self.dcss)
            if sub is None:
                raise ValueError('无法读取当前关节反馈')
            joints = sub['outputs'][self.arm_idx]['fb_joint_pos']
            current = self.kine.fk([float(v) for v in joints])
            target = self.kine.fk(list(joints_deg))
            if current is None or target is None:
                raise ValueError('FK 失败')
            poses = []
            for matrix in (current, target):
                pose = [[float(matrix[r][c]) for c in range(4)] for r in range(4)]
                if not all(math.isfinite(v) for row in pose for v in row):
                    raise ValueError('FK 返回非有限值')
                for r in range(3):
                    pose[r][3] /= 1000.
                poses.append(pose)
            if self.tcp_anchor is not None:
                distance = math.sqrt(sum((poses[1][r][3]*1000-self.tcp_anchor[r])**2
                                         for r in range(3)))
                if distance > self.envelope_radius_mm:
                    raise ValueError(f'目标距启动锚点 {distance:.1f} mm，超出包络 '
                                     f'{self.envelope_radius_mm:.1f} mm')
            response.message = json.dumps(dict(frame='sdk_base', current=poses[0], target=poses[1]))
            response.success = True
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    @feedback_protected
    def publish_eef_pose(self):
        """发布左臂末端工具位姿 /tj/info/eef_left (geometry_msgs/PoseStamped)。

        FK 自当前反馈关节角得到 TCP 位姿 (臂基坐标系, mm/度矩阵), 再
        通过程序内固定安装矩阵转换到机器人根坐标系,
        位置 xyz 为米, 姿态旋转矩阵转换为四元数 (x, y, z, w)。
        """
        if self.robot is None or self.dcss is None or self.kine is None:
            return
        sub = self.robot.subscribe(self.dcss)
        if sub is None:
            return
        joints = sub['outputs'][self.arm_idx]['fb_joint_pos']
        pose = self.kine.fk([float(v) for v in joints])
        if not pose:
            return
        pose, frame_id = self._transform_to_root(pose)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.pose.position.x = pose[0][3]
        msg.pose.position.y = pose[1][3]
        msg.pose.position.z = pose[2][3]
        qx, qy, qz, qw = self._mat_to_quat(pose)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self.eef_pub.publish(msg)

    def publish_sdk_feedback(self):
        """Publish one RT snapshot: raw joint values, receiver reference and TCP wrench.

        wrench_tcp_base: least-squares J^T w = fb_ext_torque, J from the local
        kinematics TCP (same TCP as eef_left), SDK BASE axes, N / N·m. It is an
        estimate with the SDK's sign convention; invalid samples carry a reason
        and wrench=None, never zeros. Poses are SDK BASE, millimetres.
        """
        if self.robot is None or self.kine is None or not hasattr(self.robot, 'load_feedback'):
            return
        host_ns = self.get_clock().now().nanoseconds
        try:
            fb = self.robot.load_feedback(self.arm_idx)
        except Exception as exc:
            self._latch_feedback_fault(str(exc))
            self.sdk_feedback_pub.publish(String(data=json.dumps(dict(
                schema='omi-sdk04-feedback-v1', host_ns=host_ns, valid=False, control_fault=self.feedback_fault,
                reason='feedback_unavailable: ' + str(exc)))))
            return
        controller_reason=controller_state_fault(fb.get('controller_state'))
        if controller_reason:
            self._latch_feedback_fault(controller_reason)
        if controller_reason or self.feedback_fault is not None:
            self.sdk_feedback_pub.publish(String(data=json.dumps(dict(
                schema='omi-sdk04-feedback-v1',host_ns=host_ns,arm=self.arm,
                valid=False,reason=controller_reason or 'manual_neutral_required',
                control_fault=self.feedback_fault,control_armed=False,
                wrench_tcp_base=None,**fb))))
            return
        if self.sdk_tool is None or host_ns - self.sdk_tool_read_ns >= 1_000_000_000:
            try:
                self.sdk_tool = self.robot.load_tool(self.arm_idx)
                if getattr(self, 'position_jog', False):
                    verify_position_ratios(self.sdk_tool)
            except Exception as exc:
                if getattr(self, 'position_jog', False):
                    self._latch_feedback_fault(str(exc))
                    return
                self.get_logger().warn('SDK04 tool read failed: ' + str(exc), throttle_duration_sec=5.0)
            self.sdk_tool_read_ns = host_ns
        with self.lock:
            reference = list(self.cur_joints)
        tcp = self.kine.fk(fb['q_deg'])
        ref_tcp = self.kine.fk(reference)
        jacobian = self.kine.jacobian(fb['q_deg'])
        if jacobian is None:
            wrench, details = None, dict(reason='jacobian_failed')
        else:
            wrench, details = tcp_wrench_from_joint_torque(jacobian, fb['ext_torque'])
        reason = details.pop('reason') if tcp is not None else 'fk_failed'
        message = dict(schema='omi-sdk04-feedback-v1', host_ns=host_ns, arm=self.arm,
            frame='sdk_base', pose_unit='mm', wrench_point='tcp',
            wrench_unit=['N','N','N','N·m','N·m','N·m'],
            wrench_sign='sdk_external_torque_estimate_unverified',
            valid=reason == 'ok', reason=reason,control_fault=self.feedback_fault,control_armed=self.feedback_fault is None,
            wrench_tcp_base=wrench, **details, **fb,
            jacobian=jacobian, jacobian_rows='v_m_per_rad,w_rad_per_rad', qd_unit='deg/s_unverified',
            walk_v2=True, walk_seconds=WALK_SECONDS,
            wrist_jog_start=getattr(self, 'wrist_jog_start', False),
            position_jog=getattr(self, 'position_jog', False),
            position_fast=getattr(self, 'position_fast', False),
            position_10=bool(getattr(self, 'segment', None) and not self.segment.live
                             and not getattr(self, 'position_home', False)),
            position_home=getattr(self, 'position_home', False),
            position_combo=getattr(self, 'position_combo', False),
            position_live=getattr(self, 'position_live', False),
            position_once=getattr(self, 'position_once', False),
            position_repeat=getattr(self, 'position_repeat', False),
            once_halves=getattr(getattr(self,'segment',None),'halves',0),
            position_bootstrap=bool(getattr(self, 'position_start', None) and not self.position_start.confirmed),
            walk_tag=getattr(getattr(self,'z_step',None),'tag',None),
            walk_phase=(1-self.z_step.left/self.z_step.count if getattr(getattr(self,'z_step',None),'left',0) else None),
            z_step_done=getattr(getattr(self,"z_step",None),"done",None),
            reference_joint_deg=reference, tcp_pose=tcp, reference_tcp_pose=ref_tcp,
            comp_offset_deg=list(getattr(self, 'comp_offset', [0.0] * 7)),
            local_tool=getattr(self.tk, 'tool', None),
            envelope_radius_mm=self.envelope_radius_mm,
            envelope_anchor_mm=getattr(self, "tcp_anchor", None),
            controller_tool=self.sdk_tool, calib_mode=self.calib_mode, tool_xyzabc=self.tool_xyzabc)
        if message['position_home']:
            message.update(home_q_deg=HOME_Q, home_tick=self.segment.tick, home_tag=self.segment.tag,
                           home_done=self.segment.done, home_closed=self.segment.closed)
        if message['position_combo']:
            message.update(cplus_control.feedback(self.segment))
        self.sdk_feedback_pub.publish(String(data=json.dumps(message)))

    def shutdown(self):
        if getattr(self, 'arrival_probe', None) is not None:
            self.arrival_probe.close()      # stop RT polling before the SDK link goes away
        if self.robot is not None:
            try:
                self.robot.release_robot()
            except Exception as e:
                self.get_logger().error(f'release_robot 异常: {e}')


def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False
    def request_stop(*_):
        nonlocal stopping
        if not stopping:
            stopping = True
            raise KeyboardInterrupt
    handlers = {sig:signal.signal(sig,request_stop) for sig in (signal.SIGINT,signal.SIGTERM)}
    node = None
    try:
        node = DeltaCtrlNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stopping = True  # ROS launch may forward a second Ctrl+C during cleanup.
        try:
            try:
                if node is not None:
                    try:node.shutdown()
                    finally:node.destroy_node()
            finally:
                if rclpy.ok():rclpy.shutdown()
        finally:
            for sig,handler in handlers.items():signal.signal(sig,handler)


if __name__ == '__main__':
    main()
