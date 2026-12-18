#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"

case "${1:-}" in
    --mock) python=python3; source_file=hand_tracking/mock_hand.py ;;
    "") hand_tracking/setup.sh; python=hand_tracking/.venv/bin/python; source_file=hand_tracking/hand_tracker.py ;;
    *) echo "사용법: ./mac/run_hand_teleop.sh [--mock]" >&2; exit 2 ;;
esac

# Keep the camera venv separate from the Python installation used by the existing CMake project.
build=cpp/build
if [[ ! -f $build/CMakeCache.txt || cpp/CMakeLists.txt -nt $build/mujoco_hand || ! -x $build/mujoco_hand ]]; then
    if ! python3 -c 'import mujoco' 2>/dev/null && [[ -z ${MUJOCO_DIR:-} ]]; then
        hand_tracking/setup.sh --mujoco
        export PATH="$PWD/hand_tracking/.venv/bin:$PATH"
    fi
    cmake -S cpp -B "$build" ${MUJOCO_DIR:+"-DMUJOCO_DIR=$MUJOCO_DIR"}
fi
cmake --build "$build" --target mujoco_hand -j 6

tracker=
viewer=
cleanup() {
    for pid in "$tracker" "$viewer"; do
        if [[ -n $pid ]]; then
            kill "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
echo 'SIMULATION ONLY | MuJoCo 창에서 TRACKING 확인 후 Space로 시작, Esc로 종료'
"$build/mujoco_hand" &
viewer=$!
"$python" "$source_file" &
tracker=$!
while kill -0 "$viewer" 2>/dev/null && kill -0 "$tracker" 2>/dev/null; do
    sleep 0.2
done
if ! kill -0 "$viewer" 2>/dev/null; then
    wait "$viewer"
else
    wait "$tracker"
fi
