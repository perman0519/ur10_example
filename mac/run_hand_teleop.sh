#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"

app=mujoco_hand
unset HAND_CAMERA_SESSION
if [[ $# -gt 1 ]]; then echo "한 모드만 선택하세요." >&2; exit 2; fi
case "${1:-}" in
    --mock|--jetson-mock) python=python3; source_file=hand_tracking/mock_hand.py ;;
    ""|--jetson-real|--jetson-camera-mock)
        hand_tracking/setup.sh
        python=hand_tracking/.venv/bin/python
        source_file=hand_tracking/hand_tracker.py
        ;;
    *) echo "사용법: ./mac/run_hand_teleop.sh [--mock|--jetson-mock|--jetson-camera-mock|--jetson-real]" >&2; exit 2 ;;
esac
case "${1:-}" in
    --jetson-real|--jetson-camera-mock)
        app=mujoco_hand_remote
        if [[ $1 == --jetson-camera-mock ]]; then set -- --jetson-mock; fi
        HAND_CAMERA_SESSION=$("$python" -c 'import secrets; print(secrets.randbits(63) + 1)')
        export HAND_CAMERA_SESSION
        ;;
    --jetson-mock) app=mujoco_hand_remote ;;
    *) set -- ;;
esac

# Keep the camera venv separate from the Python installation used by the existing CMake project.
build=cpp/build
if [[ ! -f $build/CMakeCache.txt || cpp/CMakeLists.txt -nt $build/$app || ! -x $build/$app ]]; then
    if ! python3 -c 'import mujoco' 2>/dev/null && [[ -z ${MUJOCO_DIR:-} ]]; then
        hand_tracking/setup.sh --mujoco
        export PATH="$PWD/hand_tracking/.venv/bin:$PATH"
    fi
    cmake -S cpp -B "$build" ${MUJOCO_DIR:+"-DMUJOCO_DIR=$MUJOCO_DIR"}
fi
cmake --build "$build" --target "$app" -j 6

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
if [[ $app == mujoco_hand ]]; then
    echo 'SIMULATION ONLY | MuJoCo 창에서 TRACKING 확인 후 Space로 시작, Esc로 종료'
else
    echo "$1 | Space를 누르는 동안 추종, X 정지 잠금, Esc 종료"
fi
"$build/$app" "$@" &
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
