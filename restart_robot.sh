#!/usr/bin/env bash
# Get live robot data again ("NO DATA" / "FROZEN" in mujoco_control.py):
# checks the robot, restarts the driver + bridge (./run_robot.sh), waits until joint data flows.
#
#   ./restart_robot.sh          # then press Play on the pendant (External Control program)
#   ./restart_robot.sh --play   # also starts the loaded pendant program over the dashboard server
#                               # (the program itself does not move the robot; it only lets the driver in)
#
# On the Mac this runs the same script on the Jetson over SSH (JETSON=user@host, default cmcjetson).
set -u
if [ "$(uname)" = Darwin ]; then
    exec ssh -t "${JETSON:-cmcjetson}" "cd ~/ur10_example && ./restart_robot.sh $*"
fi
cd "$(dirname "$0")"
ROBOT_IP=$(grep -E '^ROBOT_IP=' .env | cut -d= -f2)
ROBOT_IP=${ROBOT_IP:-192.168.0.100}
PLAY=false
[ "${1:-}" = "--play" ] && PLAY=true

dash() { { printf '%s\n' "$1"; sleep 0.5; } | nc -w 2 "$ROBOT_IP" 29999 2>/dev/null | tail -1; }
say() { printf '\n== %s\n' "$*"; }

# 1. Robot reachable and powered
say "robot $ROBOT_IP"
if ! ping -c 1 -W 2 "$ROBOT_IP" >/dev/null 2>&1; then
    echo "no ping: check the LAN cable and the PC Ethernet IP (README step 0)."
    exit 1
fi
MODE=$(dash robotmode); SAFE=$(dash safetymode)
echo "$MODE | $SAFE | program: $(dash programState)"
case "$MODE" in
    *RUNNING*) ;;
    *) echo "robot is not RUNNING: on the pendant power on and release the brakes (ON -> START), then run this again."
       exit 1 ;;
esac
case "$SAFE" in
    *NORMAL*) ;;
    *) echo "safety mode is not NORMAL: clear the protective stop on the pendant first." ;;
esac

# 2. Restart driver + bridge and wait for live joint data;
#    the driver sometimes misses RTDE right after start -> one retry.
for attempt in 1 2; do
    say "restarting driver + bridge (attempt $attempt)"
    ./run_robot.sh start || exit 1
    ok=false
    for _ in $(seq 1 30); do
        sleep 3
        line=$(tail -1 logs/bridge.log 2>/dev/null)
        hz=$(printf '%s' "$line" | sed -n 's/.*joint_states \([0-9]*\) Hz.*/\1/p')
        printf '\r  joint_states %s Hz   ' "${hz:--}"
        if [ -n "$hz" ] && [ "$hz" -ge 10 ] && ! printf '%s' "$line" | grep -q FROZEN; then ok=true; break; fi
    done
    echo
    $ok && break
done
if ! $ok; then
    echo "still no live data. Last driver errors:"
    grep -v "failed to read from it" logs/driver.log | grep -E "ERROR|died" | cut -c1-200 | tail -5
    echo "Try: pendant power off/on (or just brakes off/on), wait 30 s, run this again."
    exit 1
fi
echo "live data OK: $(printf '%s' "$line" | sed 's/.*joint_states/joint_states/' | cut -c1-120)"

# 3. External Control program
if $PLAY; then
    say "starting the pendant program"
    dash "play"
    sleep 2
fi
case "$(dash programState)" in
    PLAYING*) echo "pendant program: PLAYING -> ready. Run python linux/mujoco_control.py" ;;
    *) echo "pendant program: $(dash programState) -> press Play on the pendant (or ./restart_robot.sh --play)" ;;
esac
