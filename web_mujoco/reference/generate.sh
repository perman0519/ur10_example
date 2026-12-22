#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
repo=$(cd ../.. && pwd)
source="$repo/mac/cpp"
library=$(ls "$source"/build/mujoco/libmujoco.*.dylib | tail -1)
headers=$(python3 -c 'import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent / "include")')
mkdir -p build
c++ -std=c++20 -O2 -DMODELS_DIR="\"$repo/models\"" \
  -I"$source/include" -isystem /opt/homebrew/include/eigen3 -isystem /opt/homebrew/include -isystem "$headers" \
  native_reference.cpp "$source"/src/{controller,gripper_model,arm_ik,pick_plan}.cpp \
  "$library" -Wl,-rpath,"$(dirname "$library")" -o build/native_reference
./build/native_reference > ../tests/fixtures/native-reference.json
ls -l ../tests/fixtures/native-reference.json
