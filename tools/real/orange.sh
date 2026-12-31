#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
usage() { echo '用法 bash tools/real/orange.sh receiver|check|air|fruit'; exit 2; }
[[ $# == 1 ]] || usage
case "$1" in
    receiver) exec bash tools/real/cplus_control.sh receiver --height-70 ;;
    check) action=check; mode=air ;;
    air|fruit) action=run; mode="$1" ;;
    *) usage ;;
esac
exec bash tools/real/cplus_control.sh "$action" --height-70 --lift-mm 4 --speed 1.5 --orange "$mode"
