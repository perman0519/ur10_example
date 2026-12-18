#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
if [[ ! -x .venv/bin/python ]]; then
    python=${HAND_PYTHON:-python3.12}
    "$python" -c 'import sys,platform; sys.exit(sys.version_info[:2] != (3,12) or platform.machine() != "arm64")' || {
        echo 'ARM64 Python 3.12가 필요합니다. brew install python@3.12 후 HAND_PYTHON=/opt/homebrew/bin/python3.12 로 지정하세요.' >&2
        exit 1
    }
    "$python" -m venv .venv
fi
python=.venv/bin/python
"$python" -c 'import sys, platform; sys.exit(0 if sys.version_info[:2] == (3,12) and platform.machine() == "arm64" else "mac/hand_tracking/.venv 환경을 ARM64 Python 3.12로 다시 만드세요.")'
if [[ ${1:-} == --mujoco ]]; then
    "$python" -c 'import mujoco' 2>/dev/null || "$python" -m pip install --only-binary=:all: mujoco==4.0.1
    exit
fi
if ! "$python" - <<'PY'
import importlib.metadata as packages
from pathlib import Path
import sys
try:
    for line in Path("requirements.txt").read_text().splitlines():
        name, version = line.split("==")
        if packages.version(name) != version:
            sys.exit(1)
except packages.PackageNotFoundError:
    sys.exit(1)
PY
then
    "$python" -m pip install --only-binary=:all: -r requirements.txt
fi
"$python" -m pip check
mkdir -p .cache
model=.cache/hand_landmarker.task
sha=fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1
verify() { echo "$sha  $1" | shasum -a 256 -c - >/dev/null; }
if [[ ! -f $model ]] || ! verify "$model"; then
    tmp=$(mktemp "$model.XXXXXX")
    trap 'rm -f "$tmp"' EXIT
    curl -fLsS --retry 3 https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task -o "$tmp"
    verify "$tmp"
    mv "$tmp" "$model"
fi
