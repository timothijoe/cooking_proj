#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
case "${1:-check}" in
    check) set -- ;;
    trial) set -- --trial ;;
    check-cplus) set -- --cplus ;;
    trial-cplus) set -- --cplus --trial ;;
    check-cplus-quick) set -- --cplus --quick ;;
    trial-cplus-quick) set -- --cplus --quick --trial ;;
    trial-cplus-x) set -- --cplus --quick --one-x --trial ;;
    check-cplus-repeat) set -- --cplus --quick --one-x --repeat ;;
    trial-cplus-repeat) set -- --cplus --quick --one-x --repeat --trial ;;
    *) echo '仅支持 check、trial、check-cplus、trial-cplus、check-cplus-quick、trial-cplus-quick、trial-cplus-x、check-cplus-repeat、trial-cplus-repeat' >&2; exit 2 ;;
esac
source tools/real/env_ros.sh
export ROS_DOMAIN_ID=116 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
exec .venv/bin/python -m cooking.real.fingers_only "$@"
