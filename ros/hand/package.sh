#!/usr/bin/env bash
# Build a source bundle for an offline transfer. Never ship local .env or build caches.
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p out/hand
bundle=out/hand/ur10-hand-jetson.tar.gz
git archive --format=tar.gz --prefix=ur10-hand/ -o "$bundle" HEAD -- \
    ros/hand ros2_ws/src/ur10_bridge mac/cpp/include \
    mac/cpp/src/{controller,gripper_model,hand_control}.cpp \
    models/{ur10_cb3,ur10_control_scene,profile_table,workspace,rg2}.xml \
    models/ur10_calibration.yaml models/assets/{ur10,rg2,table,walls} \
    docs/{HAND_JETSON,HAND_TELEOP,RG2}.md
echo "$bundle ($(git rev-parse --short HEAD))"
