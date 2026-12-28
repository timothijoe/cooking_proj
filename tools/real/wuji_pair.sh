#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
mode=${1:-simulate}
case "$mode" in
  simulate) exec .venv/bin/python -m cooking.real.wuji_pair simulate ;;
  simulate-jog) exec .venv/bin/python -m cooking.real.wuji_pair simulate-jog ;;
  distance|workspace) shift; exec .venv/bin/python -m "cooking.real.arm_$mode" "$@" ;;
  receiver|check|kd|ready|jog|combo|level) ;;
  *) echo 'Unknown commissioning mode' >&2; exit 2 ;;
esac
[[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '默认离线。设备入口未开放。' >&2; exit 1; }
if [[ $mode == receiver ]]; then
    export WUJI_PAIR_ONLY=1
    exec bash tools/real/xbox0408.sh receiver
fi
source tools/real/env_ros.sh
export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
if [[ $mode == level ]]; then shift; exec .venv/bin/python -m cooking.real.wrist_level "$@"; fi
if [[ $mode == kd ]]; then exec .venv/bin/python -m cooking.real.wuji_kd "${2:-10}"; fi
exec .venv/bin/python -m cooking.real.wuji_pair "$mode"
