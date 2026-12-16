#!/usr/bin/env bash
# Gazebo UR10 goto-pose, recorded to video (native ROS 2 Jazzy, headless Xvfb display).
#   ros/gz_scenario.sh                                 10-trial scenario (SEED=1 TRIALS=10 by default)
#   ros/gz_scenario.sh --xyz 0.6,0.2,0.4 --rpy 180,0,0
# Outputs in out/: gz_scenario.mp4 (captions burned in), gz_scenario.json, gz_scenario.srt, gz_sim.log
# Exit code: 0 only if every move ends within 1 cm of its target.
set -u
set +u; source /opt/ros/jazzy/setup.bash; set -u

REPO=$(cd "$(dirname "$0")/.." && pwd)
OUT=${OUT:-$REPO/out}
SEED=${SEED:-1}
TRIALS=${TRIALS:-10}
export DISPLAY=:99
export ROS_DOMAIN_ID=${GZ_DOMAIN_ID:-42}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1
mkdir -p "$OUT"
rm -f "$OUT"/gz_scenario.* "$OUT"/raw.mp4 "$OUT"/rec_t0

pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 3
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
}
trap cleanup EXIT

setsid Xvfb :99 -screen 0 1280x720x24 +extension GLX +render -noreset >"$OUT/xvfb.log" 2>&1 &
pids+=($!)
sleep 1

echo "[gz_scenario] starting Gazebo (ur10)..."
setsid ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur10 \
  launch_rviz:=false gazebo_gui:=true world_file:="$REPO/ros/gz/ur10_scenario.sdf" \
  >"$OUT/gz_sim.log" 2>&1 &
pids+=($!)

for _ in $(seq 120); do
  grep -q "Configured and activated scaled_joint_trajectory_controller" "$OUT/gz_sim.log" && break
  sleep 1
done
if ! grep -q "Configured and activated scaled_joint_trajectory_controller" "$OUT/gz_sim.log"; then
  echo "[gz_scenario] trajectory controller never came up; see $OUT/gz_sim.log" >&2
  exit 2
fi
sleep 5  # let the GUI finish its first frames

echo "[gz_scenario] recording..."
date +%s.%N >"$OUT/rec_t0"
setsid ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 10 -video_size 1200x720 -i :99 \
  -c:v libx264 -preset ultrafast -crf 20 -pix_fmt yuv420p "$OUT/raw.mp4" &
rec=$!

if [ $# -eq 0 ]; then set -- --scenario "$TRIALS" --seed "$SEED"; fi
/usr/bin/python3 -u "$REPO/ros/gz_goto_pose.py" "$@" --out "$OUT" --t0-file "$OUT/rec_t0"
rc=$?

kill -INT "$rec"
wait "$rec"

if [ ! -f "$OUT/gz_scenario.srt" ]; then  # single move: no captions
  mv "$OUT/raw.mp4" "$OUT/gz_scenario.mp4"
  exit $rc
fi
echo "[gz_scenario] burning captions into $OUT/gz_scenario.mp4..."
ffmpeg -loglevel error -y -i "$OUT/raw.mp4" \
  -vf "subtitles=$OUT/gz_scenario.srt:force_style='FontName=DejaVu Sans,FontSize=13,Alignment=7,MarginL=20,MarginV=20,BorderStyle=3,Outline=1,BackColour=&H80000000'" \
  -c:v libx264 -preset veryfast -crf 28 -pix_fmt yuv420p "$OUT/gz_scenario.mp4" && rm -f "$OUT/raw.mp4"

echo "[gz_scenario] done (exit $rc): $OUT/gz_scenario.mp4, $OUT/gz_scenario.json"
exit $rc
