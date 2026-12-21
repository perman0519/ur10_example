#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
root=$PWD
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=${HAND_DOMAIN_ID:-74}
source /opt/ros/jazzy/setup.bash
workspace=${HAND_WORKSPACE:-$root/out/hand/workspace}
bridge=$workspace/install/ur10_bridge/lib/ur10_bridge/ur_hand_bridge

read_addresses() {
    [[ ! -f /.dockerenv ]] || { echo '실물 모드는 Jetson에서 직접 실행하세요.' >&2; exit 1; }
    [[ -r "$root/.env" ]] || { echo '현장 장비 주소를 .env에 설정하세요.' >&2; exit 1; }
    while IFS='=' read -r key value; do
        case "$key" in
            ROBOT_IP|HOST_IP|GRIPPER_IP) [[ -n ${!key:-} ]] || export "$key=$value" ;;
        esac
    done < "$root/.env"
    for pidfile in logs/bridge.pid logs/driver.pid; do
        if [[ -f $pidfile ]] && kill -0 "$(cat "$pidfile")" 2>/dev/null; then
            echo "기존 로봇 스택이 실행 중입니다. 펜던트에서 안전하게 정지하고 기존 스택을 종료하세요." >&2
            exit 1
        fi
    done
}

case "${1:-}" in
    build)
        [[ $(uname -m) == aarch64 ]] || { echo 'Linux ARM64 only'; exit 1; }
        if [[ ! -f /.dockerenv ]]; then ros/hand/prepare_mujoco.sh; fi
        mkdir -p "$workspace"
        cd "$workspace"
        export MAKEFLAGS=-j${HAND_JOBS:-2}
        colcon build --base-paths "$root/ros2_ws/src/ur10_bridge" --packages-select ur10_bridge \
            --cmake-args -DBUILD_HAND_BRIDGE=ON -DHAND_MUJOCO="$root/out/hand/mujoco-4.0.1"
        ;;
    driver-mock) exec ros/hand/mock_driver.sh ;;
    driver-real)
        read_addresses
        exec ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10 use_mock_hardware:=false \
            robot_ip:="${ROBOT_IP:?}" reverse_ip:="${HOST_IP:?}" reverse_port:=32001 script_sender_port:=32002 \
            trajectory_port:=32003 script_command_port:=32004 launch_rviz:=false headless_mode:=false \
            verify_robot_model:=true kinematics_params_file:="$root/models/ur10_calibration.yaml"
        ;;
    mock|real|docker-mock)
        [[ -x "$bridge" ]] || { echo '먼저 ros/hand/jetson.sh build를 실행하세요.'; exit 1; }
        if [[ $1 == real ]]; then read_addresses; : "${GRIPPER_IP:?}"; fi
        if [[ $1 == docker-mock && ! -f /.dockerenv ]]; then exit 2; fi
        # Keep the watchdog independent of terminal signals to the bridge.
        setsid ros/hand/guard.py "--$1" &
        guard=$!
        "$bridge" "--$1" &
        node=$!
        cleanup() {
            trap '' INT TERM HUP
            kill -TERM "$node" 2>/dev/null || true
            wait "$node" 2>/dev/null || true
            # On a crash allow the 200 ms watchdog and controller switch to complete.
            if kill -0 "$guard" 2>/dev/null; then sleep 2; fi
            kill -TERM "$guard" 2>/dev/null || true
            wait "$guard" 2>/dev/null || true
        }
        trap cleanup EXIT
        trap 'exit 130' INT TERM HUP
        wait -n "$node" "$guard"
        ;;
    stop|reset|trip) exec ros2 service call "/hand/$1" std_srvs/srv/Trigger '{}' ;;
    *) echo 'jetson.sh build | driver-mock | mock | driver-real | real | stop | reset | trip'; exit 2 ;;
esac
