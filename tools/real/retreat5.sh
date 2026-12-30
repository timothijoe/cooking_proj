#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
if (( $# > 1 )); then echo '仅支持 sim、check、trial' >&2; exit 2; fi
case "${1:-sim}" in
    sim) exec env -u COOKING_OMI_HARDWARE local/runtime/sponge_v1/bin/python -m tools.real.retreat5_sim ;;
    check) set -- --check-retreat ;;
    trial) set -- --trial-retreat ;;
    *) echo '仅支持 sim、check、trial' >&2; exit 2 ;;
esac
source tools/real/env_ros.sh
export ROS_DOMAIN_ID=116 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
exec .venv/bin/python -m cooking.real.flat_home "$@"
