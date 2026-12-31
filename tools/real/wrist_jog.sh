#!/usr/bin/env bash
# All wrist jog modes run from the cooking workspace. No hardware by default.
set -eo pipefail
cd "$(dirname "$0")/../.."
unset PYTHONPATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
options=()
unset WUJI_POSITION_JOG_ONLY WUJI_POSITION_JOG_FAST WUJI_POSITION_JOG_10 WUJI_POSITION_LIVE
if [[ ${1:-} == zt ]]; then
    shift
    options=(--zt-omi)
elif [[ ${1:-} == position || ${1:-} == position-fast || ${1:-} == position-10 || ${1:-} == position-live ]]; then
    options=(--position)
    export WUJI_POSITION_JOG_ONLY=1
    if [[ $1 == position-fast ]]; then
        options+=(--fast)
        export WUJI_POSITION_JOG_FAST=1
    elif [[ $1 == position-10 || $1 == position-live ]]; then
        options+=(--cm)
        export WUJI_POSITION_JOG_10=1
        if [[ $1 == position-live ]]; then
            options+=(--live)
            export WUJI_POSITION_LIVE=1
        fi
    fi
    shift
fi
case "${1:-offline}" in
    offline|pad) ;;
    receiver|check|run)
        [[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '默认离线，未开放设备入口。' >&2; exit 1; }
        if [[ $1 == receiver ]]; then
            [[ $# == 1 ]] || exit 2
            # The local receiver owns sdk04.lock and the B0408 confirmation.
            export WUJI_WRIST_JOG_ONLY=1
            exec bash tools/real/wuji_pair.sh receiver
        fi
        source tools/real/env_ros.sh
        export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
        ;;
    *) echo '用法 bash tools/real/wrist_jog.sh [zt|position|position-fast|position-10|position-live] [offline|pad|receiver|check|run] [--device /dev/input/js0]' >&2; exit 2 ;;
esac
exec .venv/bin/python -m cooking.real.omi_wrist_jog "${options[@]}" "$@"
