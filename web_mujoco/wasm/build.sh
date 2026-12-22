#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
repo=$(cd ../.. && pwd)
: "${EIGEN_INCLUDE:=/opt/homebrew/include/eigen3}"
: "${JSON_INCLUDE:=/opt/homebrew/include}"
: "${MUJOCO_INCLUDE:=$(python3 -c 'import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent / "include")')}"
headers=$(mktemp -d)
trap 'rm -rf "$headers"' EXIT
ln -s "$JSON_INCLUDE/nlohmann" "$headers/nlohmann"
emcc -std=c++20 -Oz -DNDEBUG -fno-exceptions -fno-rtti \
  -I"$repo/mac/cpp/include" -isystem "$EIGEN_INCLUDE" -isystem "$headers" -isystem "$MUJOCO_INCLUDE" \
  arm_ik_exports.cpp "$repo/mac/cpp/src/arm_ik.cpp" \
  -sSTANDALONE_WASM --no-entry -sFILESYSTEM=0 -sMALLOC=emmalloc \
  -sEXPORTED_FUNCTIONS=_arm_ik_input,_arm_ik_output,_arm_ik_solve \
  -o arm_ik.wasm
(cd "$repo" && shasum -a 256 mac/cpp/src/arm_ik.cpp web_mujoco/wasm/arm_ik_exports.cpp) > arm_ik.sha256
ls -l arm_ik.wasm
