#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
ws="$PWD/local/runtime/ros2"
colcon --log-base "$ws/log" build --base-paths ros2 --build-base "$ws/build" --install-base "$ws/install" --packages-up-to arm_delta_cmd marvin_msgs
