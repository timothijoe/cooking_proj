#!/usr/bin/env bash
# Use the existing B-arm receiver. Never start a receiver or a hand session here.
set -euo pipefail
cd "$(dirname "$0")/../.."
if (( $# != 0 )); then
    echo '用法：COOKING_OMI_HARDWARE=1 bash tools/real/level_once.sh' >&2
    exit 2
fi
echo '右臂单次连续调平。保留已有接收端，松开全部按键，摇杆回中。'
exec bash tools/real/xbox0408.sh level-only
