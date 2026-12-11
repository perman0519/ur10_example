#!/bin/bash
# Starts the UR driver (native ROS 2 Jazzy; run through ./run_robot.sh, which loads .env).
#
# Why a wrapper: the robot-side External Control script stops the pendant program when it
# does not receive a command from the driver within `robot_receive_timeout` (default 40 ms).
# Under Docker on macOS, stalls of 50-150 ms made the program stop after a few seconds. The timeout is not a launch argument, so we generate a copy
# of the official ur.urdf.xacro that passes ROBOT_RECEIVE_TIMEOUT to the ros2_control macro.
set -e
source /opt/ros/jazzy/setup.bash

SRC=/opt/ros/jazzy/share/ur_robot_driver/urdf/ur.urdf.xacro
DST=/tmp/ur_host.urdf.xacro
ANCHOR='non_blocking_read="${not blocking_read}"'
grep -qF "$ANCHOR" "$SRC" || { echo "start_driver.sh: anchor not found in $SRC (driver updated?)"; exit 1; }
sed "s|${ANCHOR}|${ANCHOR}\n    robot_receive_timeout=\"${ROBOT_RECEIVE_TIMEOUT:-0.2}\"|" "$SRC" > "$DST"
echo "start_driver.sh: robot_receive_timeout = ${ROBOT_RECEIVE_TIMEOUT:-0.2} s"

exec ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur10 \
  robot_ip:="${ROBOT_IP}" \
  reverse_ip:="${HOST_IP}" \
  reverse_port:=32001 \
  script_sender_port:=32002 \
  trajectory_port:=32003 \
  script_command_port:=32004 \
  use_mock_hardware:="${USE_MOCK}" \
  description_file:="$DST" \
  launch_rviz:=false
