#!/usr/bin/env bash
# Cameras, calibration, object detection, foxglove_bridge and the YOLO classifier on the Jetson.
#
#   ./run_vision.sh            # (re)start in the background, logs in logs/vision.log, logs/classifier.log
#   FOXGLOVE=false ./run_vision.sh  # local ROS 2 clients only
#   WRIST=false ./run_vision.sh     # the wrist camera is disconnected
#   WRIST_DEPTH=false ./run_vision.sh  # wrist camera colour only (automatic when it is not on USB 3)
#   ./run_vision.sh classifier # (re)start only the YOLO classifier
#   ./run_vision.sh stop
#   ./run_vision.sh status
#   ./run_vision.sh objects    # (re)start only detection + classifier, cameras and calibration keep running
# Keep the arm away from the four table markers while it starts: the first calibration needs all of them.
set -u
cd "$(dirname "$0")"
REPO=$(pwd)
LOGS=$REPO/logs
mkdir -p "$LOGS"
set +u; source /opt/ros/jazzy/setup.bash; source "$REPO/ros2_ws/install/setup.bash"; set -u

alive() { [ -f "$LOGS/$1.pid" ] && kill -0 "$(cat "$LOGS/$1.pid")" 2>/dev/null; }

stop_one() {
    alive "$1" || { rm -f "$LOGS/$1.pid"; return; }
    pgid=$(cat "$LOGS/$1.pid")
    for sig in INT TERM; do
        kill -$sig -- "-$pgid" 2>/dev/null
        for _ in $(seq 1 24); do kill -0 -- "-$pgid" 2>/dev/null || break 2; sleep 0.25; done
    done
    kill -KILL -- "-$pgid" 2>/dev/null
    rm -f "$LOGS/$1.pid"
}

start_one() {
    setsid "${@:2}" >"$LOGS/$1.log" 2>&1 < /dev/null &
    echo $! > "$LOGS/$1.pid"
}

wrist_depth() {
    local product speed
    for product in /sys/bus/usb/devices/*/idProduct; do
        [ "$(cat "$product" 2>/dev/null)" = 0b07 ] || continue
        speed=$(cat "${product%idProduct}speed")
        [ "$speed" -ge 5000 ] && echo true || echo false
        return
    done
    echo true
}

start_classifier() {
    if [ ! -x .venv-fusion/bin/python ]; then
        echo "no .venv-fusion: objects stay unnamed (README, 물체 종류)"; return
    fi
    local program=ros2_ws/install/ur10_classifier/lib/ur10_classifier/object_classifier
    if [ ! -x "$program" ]; then
        echo "classifier not built, objects stay unnamed: cd ros2_ws && colcon build --packages-select ur10_classifier"; return
    fi
    local weights=models/yolo/table-seg.pt
    [ -f "$weights" ] || weights=models/yolo/yolo11s-seg.pt
    local model=${weights%.pt}.torchscript
    if [ ! "$model" -nt "$weights" ]; then
        echo "exporting $weights for C++ ..."
        .venv-fusion/bin/python training/export.py "$weights" >"$LOGS/export.log" 2>&1 ||
            { echo "export failed, see logs/export.log"; return 1; }
    fi
    start_one classifier "$program" --ros-args -p model:="$REPO/$model"
}

case "${1:-start}" in
    start)
        C920=$(ls /dev/v4l/by-id/*C920*-video-index0 2>/dev/null | head -1)  # /dev/videoN changes when it is replugged
        [ -n "$C920" ] || { echo "C920 not found: check its USB cable"; exit 1; }
        stop_one classifier; stop_one objects; stop_one vision
        if pgrep -f "lib/ur10_vision/object_localization_node" >/dev/null; then
            echo "the cameras already run in another terminal: stop that launch first (Ctrl+C there)."; exit 1
        fi
        lsusb -t | grep -B1 -A8 "10000M\|5000M" | grep -q "Driver=uvcvideo, 5000M" || \
            echo "warning: the D435i is not on USB 3 (5000M): use a blue port and its own cable, or depth may stay off"
        DEPTH=${WRIST_DEPTH:-$(wrist_depth)}
        [ "$DEPTH" = true ] || echo "wrist camera: colour only (depth needs USB 3)"
        start_one vision ros2 launch ur10_vision dual_camera.launch.xml \
            video_device:="$(readlink -f "$C920")" foxglove:="${FOXGLOVE:-true}" wrist:="${WRIST:-true}" wrist_depth:="$DEPTH"
        start_classifier
        echo "started. Logs: tail -f logs/vision.log logs/classifier.log"
        ;;
    classifier) stop_one classifier; start_classifier ;;
    objects)
        stop_one classifier; stop_one objects
        pkill -TERM -f "lib/ur10_vision/object_localization_node"
        sleep 1
        start_one objects ros2 launch ur10_vision object_localization.launch.xml
        start_classifier
        echo "detection + classifier restarted"
        ;;
    stop) stop_one classifier; stop_one objects; stop_one vision; echo "stopped" ;;
    status)
        for n in vision objects classifier; do
            if alive "$n"; then echo "$n: running (pid $(cat "$LOGS/$n.pid"))"; else echo "$n: stopped"; fi
        done
        ;;
    *) echo "usage: $0 [start|objects|classifier|stop|status]"; exit 2 ;;
esac
