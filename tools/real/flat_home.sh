#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
if (( $# > 1 )); then echo '仅支持 check、return、check-near、near' >&2; exit 2; fi
domain=116
case "${1:-check}" in
    check) set -- ;;
    return) set -- --return-arm ;;
    check-near) domain=117; set -- --check-near ;;
    near) domain=117; set -- --near ;;
    *) echo '仅支持 check、return、check-near、near' >&2; exit 2 ;;
esac
source tools/real/env_ros.sh
export ROS_DOMAIN_ID="$domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
exec .venv/bin/python -m cooking.real.flat_home "$@"
