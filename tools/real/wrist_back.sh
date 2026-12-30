#!/usr/bin/env bash
# Single wrist-local retreat. No automatic return or receiver startup.
set -eo pipefail
cd "$(dirname "$0")/../.."
if (( $# != 2 )); then echo '用法：bash tools/real/wrist_back.sh check|run 毫米数（1 至 10）' >&2; exit 2; fi
case "$1" in
    check) set -- --check-wrist-back "$2" ;;
    run) set -- --wrist-back "$2" ;;
    *) echo '请选择 check 或 run' >&2; exit 2 ;;
esac
source tools/real/env_ros.sh
export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
exec .venv/bin/python -m cooking.real.flat_home "$@"
