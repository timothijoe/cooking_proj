#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
if (( $# > 1 )); then echo '只接受一个子命令' >&2; exit 2; fi
case "${1:-check}" in
    check|check-direct|apply|restore|reenter) domain=116 ;;
    both-check|firm-check|firm-check-direct|firm|firm-restore) domain=117 ;;
    *) echo '支持 both-check、check、check-direct、apply、restore、reenter、firm-check、firm-check-direct、firm、firm-restore' >&2; exit 2 ;;
esac
[[ ${COOKING_OMI_HARDWARE:-0} == 1 ]] || { echo '默认离线。设备入口未开放。' >&2; exit 1; }
source tools/real/env_ros.sh
export ROS_DOMAIN_ID="$domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
if [[ ${1:-check} == both-check ]]; then
    exec .venv/bin/python -u -m tools.real.dual_arm_k
fi
if [[ ${1:-check} == reenter ]]; then
    exec .venv/bin/python -u -m tools.real.arm_reenter
fi
exec .venv/bin/python -u -m tools.real.arm_k "${1:-check}"
