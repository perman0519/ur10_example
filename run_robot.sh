#!/usr/bin/env bash
# UR driver + UDP bridge, native ROS 2 Jazzy (no Docker).
#
#   ./run_robot.sh            # (re)start both in the background, logs in logs/driver.log, logs/bridge.log
#   ./run_robot.sh stop
#   ./run_robot.sh status
#   ./run_robot.sh fg         # run both in this terminal, Ctrl+C stops both
#   USE_MOCK=true ./run_robot.sh fg   # no robot needed
#   BRIDGE=cpp ./run_robot.sh         # C++ bridge (ros2_ws/src/ur10_bridge) instead of ros/ur_udp_bridge.py
set -u
cd "$(dirname "$0")"
REPO=$(pwd)
LOGS=$REPO/logs
mkdir -p "$LOGS"

while IFS= read -r line || [ -n "$line" ]; do
    case "$line" in ''|'#'*) continue ;; esac
    key=${line%%=*}
    [ -z "${!key:-}" ] && export "$line"
done < .env
export UDP_HOST=${UDP_HOST:-127.0.0.1}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}

[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy not found in /opt/ros/jazzy (README step 2)."; exit 1; }
set +u; source /opt/ros/jazzy/setup.bash; set -u

CPP_BRIDGE=$REPO/ros2_ws/install/ur10_bridge/lib/ur10_bridge/ur_bridge
case "${BRIDGE:-python}" in
    python) BRIDGE_CMD=(/usr/bin/python3 -u ros/ur_udp_bridge.py) ;;
    cpp) BRIDGE_CMD=("$CPP_BRIDGE") ;;
    *) echo "BRIDGE must be python or cpp"; exit 2 ;;
esac
case "${1:-start}" in
    start|fg) [ "${BRIDGE:-python}" = python ] || [ -x "$CPP_BRIDGE" ] || {
        echo "C++ bridge not built: cd ros2_ws && colcon build --packages-select ur10_bridge"; exit 1; } ;;
esac

alive() { [ -f "$LOGS/$1.pid" ] && kill -0 "$(cat "$LOGS/$1.pid")" 2>/dev/null; }

stop_one() {
    alive "$1" || { rm -f "$LOGS/$1.pid"; return; }
    pgid=$(cat "$LOGS/$1.pid")
    kill -INT -- "-$pgid" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 -- "-$pgid" 2>/dev/null || break; sleep 0.25; done
    kill -KILL -- "-$pgid" 2>/dev/null
    rm -f "$LOGS/$1.pid"
}

start_one() {
    setsid "${@:2}" >"$LOGS/$1.log" 2>&1 < /dev/null &
    echo $! > "$LOGS/$1.pid"
}

case "${1:-start}" in
    start)
        stop_one bridge; stop_one driver
        start_one driver bash ros/start_driver.sh
        sleep 2
        start_one bridge "${BRIDGE_CMD[@]}"
        echo "driver + ${BRIDGE:-python} bridge started (USE_MOCK=$USE_MOCK). Logs: tail -f logs/driver.log logs/bridge.log"
        ;;
    stop)
        stop_one bridge; stop_one driver
        echo "stopped"
        ;;
    status)
        for n in driver bridge; do
            if alive "$n"; then echo "$n: running (pid $(cat "$LOGS/$n.pid"))"; else echo "$n: stopped"; fi
        done
        alive bridge && tail -1 "$LOGS/bridge.log"
        ;;
    fg)
        stop_one bridge; stop_one driver
        bash ros/start_driver.sh &
        drv=$!
        sleep 2
        "${BRIDGE_CMD[@]}" &
        brg=$!
        trap 'kill -INT $brg $drv 2>/dev/null; wait' INT TERM
        wait
        ;;
    *)
        echo "usage: $0 [start|stop|status|fg]"; exit 2 ;;
esac
