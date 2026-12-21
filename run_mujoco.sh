#!/usr/bin/env bash
# Run the shared MuJoCo apps with native ROS 2 on the Jetson.
set -euo pipefail
cd "$(dirname "$0")"
repo=$PWD
state=$repo/out/mujoco-jetson
build=$state/build
python=$state/venv/bin/python
action=${1:-control}
if (( $# )); then shift; fi

case "$action" in
    -h|--help)
        echo "Usage: $0 {build|control|mirror|monitor} [arguments]"
        exit 0 ;;
    build|control|mirror|monitor) ;;
    *) echo "Unknown mode: $action (see $0 --help)" >&2; exit 2 ;;
esac

if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f ros2_ws/install/setup.bash ]]; then
    echo "Source prerequisites are missing. Install ROS 2 Jazzy and build ros2_ws (see ros2_ws/README.md)." >&2
    exit 1
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u

if [[ "$action" == build ]]; then
    # Use the staged copy on Jetsons whose ROS workspace is checked out separately.
    source_dir=$repo/mac/cpp
    if [[ -f "$state/source/mac/cpp/CMakeLists.txt" ]]; then source_dir=$state/source/mac/cpp; fi
    if [[ ! -x "$python" ]]; then python3 -m venv "$state/venv"; fi
    "$python" -m pip --disable-pip-version-check install mujoco-core==4.0.1
    mujoco_dir=$("$python" -c 'import sysconfig; print(sysconfig.get_path("platlib") + "/mujoco")')
    cmake -S "$source_dir" -B "$build" -DUR10_ROS2=ON -DBUILD_TESTING=OFF -DMUJOCO_DIR="$mujoco_dir"
    cmake --build "$build" --parallel "${MUJOCO_BUILD_JOBS:-2}" --target mujoco_control mujoco_mirror monitor
    exit
fi

program=$action
if [[ "$action" != monitor ]]; then program=mujoco_$action; fi
if [[ ! -x "$build/$program" ]]; then
    echo "MuJoCo is not built. Run $0 build first." >&2
    exit 1
fi
exec "$build/$program" "$@"
