#!/usr/bin/env bash
# Separate receiver, no live sticks and no simulated fallback in hardware mode.
set -eo pipefail
cd "$(dirname "$0")/../.."
unset PYTHONPATH WUJI_CPLUS_ONCE
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
profile=1
options=()
if [[ ${1:-} == repeat ]]; then
    shift
    profile=repeat
    options=(--repeat)
fi
[[ $# == 1 ]] || { echo '用法 bash tools/real/cplus_once.sh receiver|check|run'; exit 2; }
[[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '未开放真机入口'; exit 1; }
case "$1" in
    receiver)
        export WUJI_CPLUS_ONCE="$profile"
        exec bash tools/real/wrist_jog.sh position-10 receiver ;;
    check|run)
        source tools/real/env_ros.sh
        export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
        exec .venv/bin/python -m cooking.real.cplus_once "$1" "${options[@]}" ;;
    *) echo '仅支持 receiver、check 和 run'; exit 2 ;;
esac
