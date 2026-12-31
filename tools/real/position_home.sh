#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
unset PYTHONPATH WUJI_CPLUS_ONCE WUJI_POSITION_HOME
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
[[ $# -le 1 ]] || exit 2
case "${1:-simulate}" in
    simulate) unset COOKING_OMI_HARDWARE; exec .venv/bin/python -m tools.real.position_home_sim ;;
    receiver|check|run) ;;
    *) echo '用法 bash tools/real/position_home.sh simulate|receiver|check|run'; exit 2 ;;
esac
[[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '默认离线，未开放设备入口。'; exit 1; }
if [[ $1 == receiver ]]; then
    export WUJI_POSITION_HOME=1
    exec bash tools/real/wrist_jog.sh position-10 receiver
fi
source tools/real/env_ros.sh
export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
exec .venv/bin/python -m cooking.real.position_home "$1"
