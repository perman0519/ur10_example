#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
repo=$PWD
source /opt/ros/jazzy/setup.bash
if [[ -f ros2_ws/install/setup.bash ]]; then source ros2_ws/install/setup.bash; fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
exec rviz2 -d "$repo/ros2_ws/src/ur10_vision/config/jetson_vision.rviz" "$@"
