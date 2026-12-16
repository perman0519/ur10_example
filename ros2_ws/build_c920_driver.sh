#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
revision=c37d78c12a775162ec20c24658c3709b139aceee
driver=build/usb_cam_source
if [[ ! -d "$driver" ]]; then
    git clone --no-checkout https://github.com/ros-drivers/usb_cam.git "$driver"
    git -C "$driver" checkout --detach "$revision"
fi
if [[ $(git -C "$driver" rev-parse HEAD) != "$revision" || -n $(git -C "$driver" status --porcelain) ]]; then
    echo "Expected clean usb_cam $revision in $driver" >&2
    exit 1
fi
opencv="$PWD/build/opencv_abi/usr/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH)/cmake/opencv4"
test -f "$opencv/OpenCVConfig.cmake" || { echo "Run bash prepare_jetson_opencv.sh first" >&2; exit 1; }
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --base-paths "$driver" --packages-select usb_cam \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DOpenCV_DIR="$opencv"
test -x install/usb_cam/lib/usb_cam/usb_cam_node_exe
