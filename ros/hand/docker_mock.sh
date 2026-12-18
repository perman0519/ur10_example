#!/usr/bin/env bash
# No real driver or Compute Box address is used in this container.
set -euo pipefail
cd "$(dirname "$0")/../.."
case "${1:-}" in
    --test) network=(--network none) ;;
    "") network=(-p 127.0.0.1:9877:9877) ;;
    *) echo 'docker_mock.sh [--test]'; exit 2 ;;
esac
ros/hand/prepare_mujoco.sh
if ! docker image inspect ur10-jazzy:latest >/dev/null 2>&1; then
    docker build --platform linux/arm64 -t ur10-jazzy:latest docker
fi
exec docker run --init --rm --name ur10-hand-mock --platform linux/arm64 "${network[@]}" \
    -v "$PWD:/repo:ro" -v ur10-hand-build:/work -w /repo -e HAND_WORKSPACE=/work \
    -e ROS_DOMAIN_ID=74 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ur10-jazzy:latest \
    bash -ec '
        source /opt/ros/jazzy/setup.bash
        ros/hand/jetson.sh build
        ros/hand/jetson.sh driver-mock >/tmp/driver.log 2>&1 &
        if [[ ${1:-} == --test ]]; then
            ros/hand/jetson.sh docker-mock &
            python3 ros/hand/test_mock.py
            cd /work
            colcon test --base-paths /repo/ros2_ws/src/ur10_bridge --packages-select ur10_bridge --return-code-on-test-failure
            colcon test-result --verbose
        else
            exec ros/hand/jetson.sh docker-mock
        fi
    ' bash "${1:-}"
