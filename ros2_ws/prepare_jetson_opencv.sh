#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
arch=$(dpkg-architecture -qDEB_HOST_MULTIARCH)
version=$(dpkg-query -W -f='${Version}' libopencv-core406t64)
mkdir -p opencv_abi
touch opencv_abi/COLCON_IGNORE
cd opencv_abi
packages=("libopencv-dev=$version")
for module in core imgproc calib3d features2d flann objdetect contrib imgcodecs; do
    packages+=("libopencv-$module-dev=$version")
done
apt-get download "${packages[@]}" "libopencv-videostab406t64=$version" "libopencv-superres406t64=$version"
for package in ./*.deb; do
    dpkg-deb -x "$package" .
done
for library in /usr/lib/"$arch"/libopencv*.so.4.6.0; do
    target="usr/lib/$arch/$(basename "$library")"
    if [[ ! -e "$target" ]]; then
        ln -s "$library" "$target"
    fi
done
test -f "usr/lib/$arch/cmake/opencv4/OpenCVConfig.cmake"
