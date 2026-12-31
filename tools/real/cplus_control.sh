#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
unset PYTHONPATH WUJI_POSITION_HOME WUJI_CPLUS_ONCE
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
[[ $# -ge 1 ]] || { echo '用法 bash tools/real/cplus_control.sh receiver|check|run [--height-70 | --height] [--lift-mm 3|4|5 --speed 1|1.5]'; exit 2; }
[[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '默认离线，未开放设备入口。'; exit 1; }
case "$1" in
    receiver)
        if [[ $# == 2 && $2 == --height-70 ]]; then
            export WUJI_CPLUS_ONCE=height70
        elif [[ $# == 1 ]]; then
            export WUJI_CPLUS_ONCE=control
        else
            echo '接收端只支持 receiver 或 receiver --height-70'; exit 2
        fi
        exec bash tools/real/wrist_jog.sh position-10 receiver ;;
    check|run)
        source tools/real/env_ros.sh
        export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
        exec .venv/bin/python -m cooking.real.cplus_control "$@" ;;
    *) echo '仅支持 receiver、check 和 run'; exit 2 ;;
esac
