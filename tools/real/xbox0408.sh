#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
mode=${1:-preview}
set --
[[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '默认离线。设备入口未开放。' >&2; exit 1; }
source tools/real/env_ros.sh
export ROS_DOMAIN_ID=116 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
radius=100.0
watchdog=0.25
if [[ ${WUJI_PAIR_ONLY:-0} == 1 ]]; then
    [[ $mode == receiver ]] || exit 2
    export ROS_DOMAIN_ID=117
    radius=21.0
    watchdog=0.12
    if [[ ${WUJI_POSITION_HOME:-0} == 1 ]]; then
        radius=$(/usr/bin/python3 -c 'from arm_delta_cmd.position_home import HOME_RADIUS; print(HOME_RADIUS)')
    elif [[ ${WUJI_CPLUS_ONCE:-0} == height70 ]]; then
        radius=$(/usr/bin/python3 -c 'from arm_delta_cmd.cplus_height import MANUAL_ENVELOPE; print(MANUAL_ENVELOPE)')
    elif [[ ${WUJI_POSITION_LIVE:-0} == 1 || ${WUJI_CPLUS_ONCE:-0} == repeat || ${WUJI_CPLUS_ONCE:-0} == control ]]; then
        radius=$(/usr/bin/python3 -c 'from arm_delta_cmd.wrist_step import LIVE_ENVELOPE; print(LIVE_ENVELOPE)')
    fi
    echo "独立悬空联动接收端，域 117，手腕包络 ${radius} mm"
fi
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export OMI_SDK04_DIR="$PWD/vendor/essential/teleop/tianji_v0408/readwait"
topic=/omi/xbox0408/frames_v1
start_mode=3
mode_name=关节阻抗
if [[ ${WUJI_POSITION_JOG_ONLY:-0} == 1 ]]; then
    [[ $mode == receiver && ${WUJI_PAIR_ONLY:-0} == 1 && ${WUJI_WRIST_JOG_ONLY:-0} == 1 ]] || exit 2
    start_mode=1
    mode_name='位置跟随（仅右腕水平点动，速度及加速度倍率 1%～10%）'
    if [[ ${WUJI_POSITION_HOME:-0} == 1 ]]; then
        mode_name='位置跟随（仅右臂回平掌悬停 01，一次，右手只读）'
    elif [[ ${WUJI_POSITION_LIVE:-0} == 1 ]]; then
        mode_name='位置跟随（右腕连续水平移动，上限 10 mm/s，速度及加速度倍率 1%～10%）'
    elif [[ ${WUJI_CPLUS_ONCE:-0} == height70 ]]; then
        mode_name='位置跟随（右腕手动调高 v4，下 70 至上 30 mm，每次 X 后退 5 mm，最多 10 轮，不检测接触）'
    elif [[ ${WUJI_CPLUS_ONCE:-0} == control ]]; then
        mode_name='位置跟随（常驻 A 预摆、X 逐轮倒手、Y 回平掌悬停 01、可选悬空调高）'
        echo '常驻控制，以平掌悬停 01 为中心，每轮后退 5 mm，最多 10 轮后需回位。'
    elif [[ ${WUJI_CPLUS_ONCE:-0} == repeat ]]; then
        mode_name='位置跟随（C+ 逐次联动，最多 10 轮 × 5 mm）'
        echo '右腕逐次联动接收端，单击一轮，累计最多 50 mm。启动时不控制手指。'
    elif [[ ${WUJI_CPLUS_ONCE:-0} == 1 ]]; then
        mode_name='位置跟随（仅 C+ 单轮联动，向后 2 × 2.5 mm）'
        echo '右腕单轮联动接收端，最多两段。启动时不控制手指。'
    elif [[ ${WUJI_POSITION_JOG_10:-0} == 1 ]]; then echo '右腕位置点动，3 mm 单步，上限 10 mm/s'; fi
    if [[ ${WUJI_POSITION_JOG_FAST:-0} == 1 ]]; then echo '右腕位置快档，水平速度上限 1.6 mm/s'; fi
fi
# WUJI Hand 2, B arm. SDK order: kg, COM xyz (mm), Ixx Ixy Ixz Iyy Iyz Izz.
# Historical identification only, do not apply: Izz 0.03 > Ixx + Iyy 0.008.
# [1.5,0.0,0.0,80.0,0.004,0.0,0.0,0.004,0.0,0.03]
# Latest identification, validate before any live launch.
tool_dynamic_params='[0.886397,0.772105,-15.452606,88.281996,0.007492,0.000000,0.000000,0.001000,0.000000,0.008881]'
case "$mode" in
  check|receiver|args)
    /usr/bin/python3 - <<'PY'
import os
from arm_delta_cmd.sdk04 import load_sdk, Robot04
robot=Robot04(load_sdk(os.environ['OMI_SDK04_DIR']))
v=robot.native.get_sdk_version()
print('SDK',v)
if int(v,16)>>8 != 0x0408:
    raise SystemExit('Expected SDK 0408')
PY
    echo "B 臂 WUJI Hand 2 工具参数（质量、重心、惯量）：$tool_dynamic_params"
    /usr/bin/python3 - "$tool_dynamic_params" "$mode" <<'PY'
import sys, json, numpy as np
v = np.array(json.loads(sys.argv[1]), dtype=float)
if v.shape != (10,) or not np.isfinite(v).all() or v[0] <= 0:
    raise SystemExit('工具参数无效，未连接控制器')
xx,xy,xz,yy,yz,zz = v[4:]
a,b,c = np.linalg.eigvalsh([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
if a <= 0:
    raise SystemExit('惯量矩阵非正定，拒绝启动')
if c > a+b+1e-12:
    print(f'警告：辨识惯量不满足刚体约束 {a:.6f}+{b:.6f} < {c:.6f}。', file=sys.stderr)
    confirmed = [0.886397,0.772105,-15.452606,88.281996,0.007492,0.,0.,0.001,0.,0.008881]
    if sys.argv[2] == 'check' or not np.array_equal(v, confirmed):
        raise SystemExit(1)
    print('仅允许核对已确认的右手配置，不写入工具参数，不切换模式。')
PY
    if [[ $mode == check ]]; then exit 0; fi
    if [[ $mode == args ]]; then
      set -- --show-args
    else
      echo "将连接 6.6.7.190 B 臂（右臂），只沿用已有的 WUJI 参数和${mode_name}，任何不匹配均退出。"
      echo "TCP 仍在法兰。请核实上方辨识参数对应当前右手安装。"
      read -r -p '核实工具和负载、清空工作区、确认急停可用且无其他控制程序后输入 B0408：' answer
      [[ $answer == B0408 ]] || exit 1
    fi
    if [[ $mode == receiver ]]; then
      mkdir -p local/research/recordings/omi_right
      exec 9>>local/research/recordings/omi_right/sdk04.lock
      flock -n 9 || { echo 'SDK04 正被占用，未启动 receiver' >&2; exit 1; }
    fi
    export OMI_XBOX_REUSE_STATE=1
    if [[ ${WUJI_POSITION_JOG_10:-0} == 1 ]]; then watchdog=0.06; fi
    exec ros2 launch "$@" arm_delta_cmd delta_ctrl.launch.py \
      sdk04_dir:="$OMI_SDK04_DIR" robot_ip:=6.6.7.190 arm:=B \
      connect_on_start:=true motion_authorized:=true manual_delta_topic:="$topic" \
      delta_topic:=/omi/action/decision delta_frame:=base ctrl_rate:=200.0 \
      max_step_deg:=2.0 envelope_radius_mm:="$radius" manual_timeout:="$watchdog" start_mode:="$start_mode" calib_mode:=identity \
      'tool_xyzabc:=[0.0,0.0,0.0,0.0,0.0,0.0]' \
      "tool_dynamic_params:=$tool_dynamic_params" publish_root_tf:=none ;;
  level-check) exec .venv/bin/python -m cooking.real.wrist_level ;;
  level-trial) exec .venv/bin/python -m cooking.real.level_only --trial ;;
  level-only) exec .venv/bin/python -m cooking.real.level_only ;;
  step-cycle-check) exec .venv/bin/python -m cooking.real.wuji_cycle ;;
  preview|pad|step-cycle-level|step|step-preview|step-hand|step-hand-preview|step-cycle|step-cycle-preview|step-cycle-thumb|step-cycle-thumb-preview)
    if [[ $mode == pad || $mode == step || $mode == step-hand || $mode == step-cycle || $mode == step-cycle-thumb ]]; then set -- --execute --topic "$topic"; fi
    if [[ $mode == step-cycle-level ]]; then set -- --level-lock --execute --topic "$topic"; fi
    if [[ $mode == step-cycle* ]]; then
      fingers=three
      if [[ $mode == step-cycle-thumb* ]]; then fingers=thumb; fi
      set -- --step-hand --finger-cycle "$fingers" "$@"
    fi
    if [[ $mode == step-hand* ]]; then set -- --step-hand "$@"; fi
    if [[ $mode == step* ]]; then set -- --z-step "$@"; fi
    exec .venv/bin/python -m cooking.real.gamepad --xbox-frames --no-gripper --device /dev/input/js0 \
      --output-convention sdk-base-aligned --speed-mm-s 5 --rotation-deg-s 2 "$@" ;;
  *) echo 'Usage: bash tools/real/xbox0408.sh {check|level-check|level-trial|level-only|step-cycle-check|preview|receiver|pad|step|step-preview|step-hand|step-hand-preview|step-cycle|step-cycle-preview|step-cycle-thumb|step-cycle-thumb-preview}' >&2; exit 2 ;;
esac
