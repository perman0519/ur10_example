#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
src=/opt/ros/jazzy/share/ur_robot_driver/urdf/ur.urdf.xacro
tmp=$(mktemp -d)
trap 'rm -r "$tmp"' EXIT
sed "s|\$(find ur_description)/config/initial_positions.yaml|$PWD/mock_home.yaml|" "$src" > "$tmp/mock.urdf.xacro"
grep -q mock_home "$tmp/mock.urdf.xacro"
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10 robot_ip:=127.0.0.1 \
  use_mock_hardware:=true launch_rviz:=false launch_dashboard_client:=false description_file:="$tmp/mock.urdf.xacro"
