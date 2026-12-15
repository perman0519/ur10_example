#!/usr/bin/env bash
# Restart the UR driver + bridge on the Jetson ("NO DATA" / "FROZEN" in mujoco_control.py).
#
#   ./restart_robot.sh          # then press Play on the pendant (External Control program)
#   ./restart_robot.sh --play   # also starts the loaded pendant program over the dashboard server
#   JETSON=user@host ./restart_robot.sh
exec ssh -t "${JETSON:-cmcjetson}" "cd ~/ur10_example && ./restart_robot.sh $*"
