#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p out/hand
cd out/hand
sha=e16dc0ed24d31279bce674bd03b9f8ef75f209d1189befe67b7c3b366978a6b3
verify() {
    if command -v sha256sum >/dev/null; then
        echo "$sha  $1" | sha256sum -c -
    else
        echo "$sha  $1" | shasum -a 256 -c -
    fi
}
if [[ ! -f mujoco.tar.gz ]] || ! verify mujoco.tar.gz; then
    curl -fLsS --retry 3 https://github.com/google-deepmind/mujoco/releases/download/4.0.1/mujoco-4.0.1-linux-aarch64.tar.gz -o mujoco.tar.gz.part
    verify mujoco.tar.gz.part
    mv mujoco.tar.gz.part mujoco.tar.gz
fi
tar xzf mujoco.tar.gz mujoco-4.0.1/include mujoco-4.0.1/lib
