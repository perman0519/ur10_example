# UR10 고정식 듀얼 카메라 보정

Jetson에서 ROS 2 Jazzy로 실행한다. Mac의 Docker, 로봇 연결, Point Cloud, IMU는 필요 없다. 관절 명령이나 UDP 제어를 발행하지 않는다. 기존 Mac YOLO는 여전히 예전 JSON을 읽으므로 이 노드를 실행해도 자동으로 새 보정값을 쓰지 않는다.

## 빌드

작업 경로는 Jetson의 `~/ur10_example/ros2_ws`. 기존 드라이버와 C920 YAML은 그대로 둔다. 새 장비에서는 colcon, ament_cmake, GTest, Eigen3, yaml-cpp, OpenCV (ArUco 포함), ROS 패키지 의존성을 먼저 준비한다.

```bash
cd ~/ur10_example/ros2_ws
source /opt/ros/jazzy/setup.bash
# NVIDIA OpenCV 4.8과 Ubuntu cv_bridge 4.6이 혼재한 현재 Jetson에서 최초 1회
bash prepare_jetson_opencv.sh
# Jetson Jazzy usb_cam 0.8.1 시각 변환 오류 수정 (최초 1회)
sudo apt-get install --no-install-recommends libavcodec-dev libavutil-dev libswscale-dev
bash build_c920_driver.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select ur10_vision
colcon test-result --verbose
source install/setup.bash
```

준비 스크립트는 Ubuntu 24.04의 설치된 libopencv-core406t64 버전에 맞는 개발 파일을 apt로 내려받아 opencv_abi에만 푼다. 시스템 OpenCV를 교체하지 않는다. build를 지워도 남으며, libopencv-core406t64가 올라가면 다시 실행한다. 빌드는 cmake/opencv.cmake가 여기의 4.6을 자동으로 고르고, 없어서 4.8이 잡히면 중단한다. ROS와 OpenCV가 일치하는 일반 환경에서는 생략한다. OpenCV 4.6은 contrib의 aruco, 4.7 이상은 objdetect를 사용한다.

## C920 시각 확인

기존 Jetson usb_cam 0.8.1은 V4L2 monotonic → ROS epoch 변환 중 이미 µs인 tv_usec을 다시 1000으로 나눴다. 시작 시점마다 달라지는 오차이므로 상수 차감이나 수신 시각 덮어쓰기를 하지 않는다. build_c920_driver.sh는 [공식 시각 수정](https://github.com/ros-drivers/usb_cam/commit/ee0a2f76d8ccf5a4e1e5e88127689d30ba36f243)과 FFmpeg 호환 수정이 포함된 c37d78c를 워크스페이스에만 설치한다. build 또는 install을 지웠다면 다시 빌드한다.

**카메라를 시작하는 터미널**에서 아래 환경을 먼저 적용한다. 이미 실행 중인 드라이버는 source만으로 바뀌지 않는다. 기존 jetson_cameras.launch.xml에도 동일하게 적용된다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ur10_example/ros2_ws/install/setup.bash
ros2 pkg prefix usb_cam
# ~/ur10_example/ros2_ws/install/usb_cam 경로인지 확인
```

실행 후 `ros2 topic delay /webcam/image_raw --window 30`으로 확인한다. 동일한 YUYV 1280×720 10 FPS에서 수정 전 ROS 헤더 기준 약 932 ms, 수정 후 약 100~110 ms였다. V4L2 timestamp에서 dequeue까지는 각각 약 88 ms와 84 ms였다. 이는 젯슨 내부 측정이며 Mac의 화면 표시 지연이나 두 카메라의 실제 노출 동기화를 뜻하지 않는다.

## 실행 (한 가지만 선택)

```bash
ros2 node list
# 이미 /webcam/usb_cam, /camera/camera, /foxglove_bridge 실행 중
ros2 launch ur10_vision auto_calibration.launch.xml
# 또는 launch 없이 같은 기본 설정으로 실행
ros2 run ur10_vision auto_calibration_node
# 카메라와 Bridge를 전부 종료한 상태에서만 전체 실행
ros2 launch ur10_vision dual_camera.launch.xml
```

Jetson 데스크톱에서 카메라와 감지 결과를 한 화면에 보려면 저장소 최상위에서 `./run_rviz.sh`를 실행하세요. RViz2 왼쪽에는 `base` 기준 격자, TF, 보정 마커와 3D 물체가 표시됩니다. 오른쪽에는 C920 컬러, D435i 컬러와 정렬 깊이, 물체 감지 오버레이가 열립니다. RViz2는 기존 카메라 노드가 발행하는 ROS 2 토픽을 구독합니다.

기본 C920은 USB 이름(`/dev/v4l/by-id`의 C920)으로 찾으며 1280×720, YUYV 15 FPS 요청(현 기기 실제 10 FPS)이다. 전체 실행에 `pixel_format:=mjpeg2rgb`를 붙이면 15 FPS를 요청할 수 있다. `video_device:=/dev/v4l/by-id/...`와 `camera_info_url:=file:///절대경로/camera_c920.yaml`도 지원한다. 기본 파일은 Jetson의 `~/ur10_example/models/camera_c920.yaml`이다. D435i RGB·깊이는 848×480 15 FPS, align_depth 활성화. 실제 드라이버의 Point Cloud 파라미터는 `pointcloud__neon_.enable`이며 여기서는 건드리지 않는다.

D435i는 `device_type`으로 고정해서 고르고 시작할 때 초기화한다. 그래도 가끔 깊이가 15 FPS가 아니라 약 30 FPS로 켜져 정렬 깊이가 1 Hz 안팎으로 떨어지고 `/objects/status`가 `RGB-D expired`가 된다(2026-12-18, 재시작 6번 중 1번, 원인 미확인). 이때는 `./run_vision.sh`를 다시 실행한다.

손목의 D435(시리얼 832112073135)는 15초 뒤 별도 노드 `/wrist/d435`로 켜진다. Foxglove에서 `/wrist/d435/color/image_raw/compressed`를 선택한다. 컬러 640×480, 깊이 480×270, 모두 15 FPS이다. USB 2 연결에서는 깊이를 켜면 통신 오류(-71)로 끊기므로 `run_vision.sh`가 USB 속도를 보고 컬러만 켠다. launch를 직접 실행할 때는 `wrist_depth:=false`를 붙인다. 손목 카메라를 빼려면 `wrist:=false`를 붙인다. 충돌 검사에는 쓰이지 않는다.

`ur10_classifier`가 손목 영상에서도 물체를 찾는다(초당 최대 5번). Foxglove에서 `/wrist/objects/preview/compressed`를 선택한다. `/wrist/objects/labels`(JSON)에는 이름, 신뢰도, 픽셀 위치가 나온다. 모델은 고정 카메라에서 작게 보이는 물체로 학습됐으므로 손목 영상을 320 px로 줄여서 넣는다(2026-12-18: 640 px에서는 케이블이 0.79, 큰 마우스는 조각나서 0.6이었고 320 px에서는 마우스만 0.91~0.95). 신뢰도 0.6 미만(`wrist_confidence`)은 버린다. 그리퍼가 아래를 볼 때는 플랜지 높이에서 `wrist_camera_drop_m`(카메라가 플랜지보다 낮은 거리, 0.08 m)을 빼서 거리를 구하고, 알려진 너비로 계산한 크기의 0.55~1.6배를 벗어나면 버린다. 남은 것 중 같은 종류는 가장 확실한 하나만 쓴다. 그리퍼 손가락이 화면에 보이게 달았으면 `wrist_finger_px`(x y 너비 높이)로 그 자리를 제외한다. 손목 깊이가 있으면 플랜지 높이 대신 깊이로 잰 거리로 크기를 검사한다.

`/wrist/objects/labels`의 물체마다 `depth`가 있다(m, 못 재면 `null`). `distance`(표면까지 거리), `height`(상판 위 높이), `length`, `width`, `camera`(윗면 가운데, 컬러 카메라 좌표), `points`(쓴 픽셀 수)이다. 같은 깊이 영상에서 구한 상판 평면이 기준이라 로봇이 꺼져 있어도 나온다. 로봇이 자세를 보내고 멈춰 있으면 `base`(로봇 좌표)도 나온다. 로봇 동작에는 쓰지 않는다. 측정값과 한계는 [인수인계 문서 12장](../docs/HANDOVER.md)에 있다.

손목 카메라가 위에서 내려다보고 멈춰 있으면(0.6초) 납작한 물체의 위치와 방향도 `x`, `y`, `yaw`로 낸다. 플랜지 자세는 로봇이 보고하는 `/tcp_pose_broadcaster/pose`(펜던트 TCP가 0이어야 한다), 카메라 장착 위치는 `config/wrist_camera.yaml`을 쓴다. `ur10_vision`은 고정 카메라가 본 물체가 8 mm 넘게 움직이기 전까지 이 위치를 대신 쓰고 `views`를 3으로 낸다. **손목 카메라를 다시 달면 `wrist_camera.yaml`을 새로 구해야 한다.** 2026-12-18 저녁에 카메라를 다시 단 뒤 마커 사진 10장으로 다시 구했고 오차는 1.3 px이다. 이때 `table_markers.yaml`의 마커 좌표도 최대 8 mm 고쳤다.

실측 크기를 아는 물체는 `config/object_sizes.yaml`(길이, 너비, 높이 m)에 적는다. 마우스는 104×58×32 mm이다(길이와 너비는 제원, 높이는 깊이 카메라로 잰 최댓값). 상자는 75×75×105 mm이다. YOLO가 모르는 물체라서, 이름이 없고 깊이로 잰 높이가 65~145 mm, 긴 변이 45~150 mm이면 `box`로 본다. 비슷한 크기의 다른 물체도 `box`가 된다. 이름이 확인되면 미리보기와 3D 마커의 주황 상자를 이 크기로 그린다. 고정 카메라 화면은 실제 크기의 3D 상자이고, 손목 화면은 로봇 좌표 보정이 없어서 길이:너비 비율만 맞춘 사각형이다. 가려진 쪽은 비율로 채운다. `/objects/detections`, `/objects/status`, MuJoCo 목록과 로봇 동작도 이 크기를 쓴다.

설정 파일은 패키지의 config 디렉터리에 있다. 수정 후 다시 빌드하거나 launch에 `config:=/절대경로/calibration.yaml table:=/절대경로/table_markers.yaml`을 넘긴다. 노드 직접 실행 시 `--ros-args -p config:=... -p table:=... -p output_dir:=...`을 사용한다.

```bash
ros2 topic echo /calibration/status --field data --once
ros2 service call /calibration/recalibrate std_srvs/srv/Trigger '{}'
ros2 run tf2_ros tf2_echo base c920_optical_frame
ros2 run tf2_ros tf2_echo base camera_color_optical_frame
ros2 run tf2_ros tf2_echo c920_optical_frame camera_color_optical_frame
```

## RGB와 정렬 Depth 시간 동기화

Jetson Fast DDS의 기본 공유 메모리 크기로는 C920 raw를 두 노드가 동시에 수신할 때 누락이 있었다. 전체 launch는 C920에만 32 MiB 전송 버퍼를 지정한다. C920을 따로 시작할 때는 그 프로세스에 `FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share ur10_vision)/config/c920_dds.xml"` 환경 변수를 지정한다. 이미 실행 중인 드라이버에는 소급 적용되지 않는다.

`dual_camera.launch.xml`과 `auto_calibration.launch.xml`은 camera_sync_node도 시작한다. 정적 보정은 기존처럼 각 카메라를 독립 처리한다. 보정만 원하면 `ros2 launch ur10_vision auto_calibration.launch.xml start_sync:=false` 또는 기존 ros2 run 명령을 쓴다.

```bash
source ~/ur10_example/ros2_ws/install/setup.bash
ros2 node list
# 카메라는 실행 중이고 /camera_sync_node가 없을 때만
ros2 launch ur10_vision camera_sync.launch.xml
# 다른 터미널에서
ros2 topic echo /camera_sync/status --field data --once
ros2 topic echo /camera_sync/pair --qos-reliability reliable --no-arr --once
ros2 topic echo /camera_sync/rgbd --qos-reliability reliable --no-arr --once
```

- C920을 기준으로 D435i Color에서 기준 시각 직전과 직후의 후보를 비교한다. 영상 도착 순서가 아니라 원본 header.stamp로 매칭한다. 다음 후보가 오기까지 보통 D435i 한 프레임 이내를 더 기다린다. 프레임은 재사용하지 않으며 오래됐거나 역순이거나 허용 차이를 넘는 관측은 버린다. 카메라별 큐는 6개, 최대 나이는 350 ms이다.
- `/camera_sync/pair`는 Jetson 로컬 처리용 ur10_vision/msg/CameraPair (Reliable, depth 1)다. c920과 d435i는 원본 sensor_msgs/Image이며 d435i_minus_c920_ns가 양수면 D435i 쪽 시각이 더 늦다. 한 메시지에 넣어 서로 다른 쌍이 섞이지 않게 한다. 구독자가 없으면 원본을 복사하지 않는다. Depth는 포함하지 않는다. 3D 좌표를 쓸 때는 별도로 보정 상태와 시각을 확인한다.
- 동기화 입력 두 개는 현재 발행자의 QoS에 맞춰 Reliable, depth 2를 사용한다. 다른 카메라가 Best Effort로만 발행할 경우 sync.yaml의 reliable_inputs를 false로 설정한다. pairs_hz는 매칭 속도이며 소비자 수신률과 다를 수 있다. 15 FPS에서 10 FPS를 맞추므로 D435i 쪽은 정상 상태에서도 초당 약 5개를 버린다.
- Foxglove는 Image에 `/camera_sync/preview/compressed` (왼쪽 C920, 오른쪽 D435i), Plot에 `/camera_sync/skew_ms` (부호 포함), Raw Messages에 `/camera_sync/status`를 선택한다. 통계는 최근 최대 100쌍의 절대 시각 차이와 누적 폐기 수다. 1초간 새 쌍이 없으면 NO_PAIRS이다. 미리보기는 구독 시에만 최대 3 Hz이며 원본 페어 속도와 다르다.
- `config/sync.yaml`의 max_skew_ms 기본값은 35 ms다. 15 FPS의 반 주기가 약 33.3 ms인 점을 고려한 값이다. 더 엄격한 제한은 전송되는 쌍 수를 줄인다. 단독 launch에 `sync_config:=/절대경로/sync.yaml`을 넘길 수 있다. C920의 수정된 드라이버와 D435i global_time이 전제다. 이 방식은 하드웨어 트리거나 노출 시각 교정이 아니다. 물체 이동 중 실효 시간차는 두 화면에서 공통으로 보이는 점멸 광원 등으로 별도 검증한다.

실기 동시 구독 시험: C920 10 FPS, D435i RGB 15 FPS에서 초당 약 10쌍. 원본 217쌍의 헤더를 다시 계산한 절대 차이 평균 16.61 ms, 최대 29.65 ms, 35 ms 초과 또는 메시지의 차이 값과 불일치한 쌍은 0개였다. 동시 수신한 보정 valid 220건은 모두 true였다. 이 수치는 해당 구간의 관측값이지 실제 노출 동시성 보장이 아니다.

### RGB-D 원본과 미리보기

- Jetson 로컬 구독: `/camera_sync/rgbd` (ur10_vision/msg/SyncedRgbd, Reliable, depth 1). `rgb.c920`, `rgb.d435i`, `aligned_depth`에 원본 Image를 그대로 담는다. `rgb.d435i_minus_c920_ns`는 RGB 간 시각 차이다. 한 묶음은 약 3.88 MB로, 원격 구독보다는 Jetson에서 처리한다.
- `/camera/camera/aligned_depth_to_color/image_raw`의 header.stamp가 D435i Color와 나노초 단위로 정확히 일치하고 frame_id·해상도가 같으며 16UC1인 경우만 허용한다. Depth가 먼저 와도 매칭하며 없으면 인접 프레임으로 대체하지 않는다. 동일한 ROS 헤더는 물리적 동시 노출을 보장하지 않는다.
- 기존 RGB 쌍은 Depth 없이도 발행한다. `/camera_sync/status`의 rgbd_state, rgbd_count, rgbd_hz, rgb_without_depth(짝을 못 찾은 RGB 쌍), depth_unused(선택되지 않은 Depth 포함), invalid_rgbd(형식이나 유효 시간 위반)를 확인한다. 15 FPS 중 일부만 10 FPS 출력에 쓰이므로 depth_unused 증가는 정상이다.
- Foxglove Image: `/camera_sync/rgbd_preview/compressed`. 왼쪽부터 C920, D435i Color, 정렬 Depth이다. 컬러맵은 0~3000 원본값 범위를 표시하고 무효값 0은 검정이다. 측정에는 JPEG 대신 16비트 원본을 쓰고 실제 깊이 단위를 확인한다. 재시작 시 기존 launch 명령 그대로 사용한다.

실기 시험(2026-12-15): 24초 동시 구독 중 수신한 195묶음에서 D435i RGB와 Depth의 시각·frame_id 불일치, 중복 및 RGB 35 ms 초과는 모두 0건이었다. RGB 절대 시각 차이는 평균 16.84 ms, 최대 33.32 ms였다. 보정 valid 219건 모두 true, Mac의 Foxglove 터널에서 1920×360 JPEG 수신을 확인했다. 해당 시험 종료 시 노드 누계는 RGB 715쌍 중 RGB-D 660묶음, 미매칭 55쌍이었다. 매칭된 결과만 사용하고 모든 RGB 쌍에 Depth가 있다고 가정하지 않는다.

## D435i 픽셀 → UR10 base XYZ

`dual_camera.launch.xml` 또는 기본 `auto_calibration.launch.xml`이 동기화와 함께 depth_xyz_node를 실행한다. 별도 실행 시에는 보정과 RGB-D 동기화가 이미 활성화돼 있어야 한다. 자동 시작을 끄려면 `start_xyz:=false`를 지정한다. 이 노드는 조회 전용이며 로봇 명령을 발행하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ur10_example/ros2_ws/install/setup.bash
ros2 node list
# depth_xyz_node가 아직 없을 때만
ros2 launch ur10_vision depth_xyz.launch.xml
```

같은 환경을 source한 다른 터미널에서:

```bash
ros2 service call /vision/pixel_to_base ur10_vision/srv/PixelToBase "{u: 424, v: 240}"
ros2 topic echo /vision/base_xyz --once
ros2 topic echo /vision/xyz_status --once
ros2 param set /depth_xyz_node pixel "[424, 240]"
ros2 param set /depth_xyz_node pixel "[-1, -1]"
```

- 입력은 **D435i 원본 RGB** 픽셀이다. 좌상단 (0,0), 오른쪽 u, 아래 v이고 현재 848×480이다. C920이나 리사이즈된 3분할 미리보기의 픽셀을 그대로 넣지 않는다. 서비스는 1회 조회이며 모니터링 위치를 바꾸지 않는다. stamp_ns 생략 또는 0은 최신 매칭 프레임이다. 물체 검출 결과에는 해당 RGB-D의 D435i stamp를 ns 정수로 넣는다. 정확한 시각이 캐시에 없으면 다른 프레임으로 대체하지 않는다.
- 응답은 **success=true일 때만** 사용한다. optical과 base는 같은 원본 시각의 geometry_msgs/PointStamped(m)이다. optical의 Z는 광축 방향 깊이이며 카메라까지의 직선거리가 아니다. base는 UR 제어기 기준이고 base_link가 아니다. base.z는 장착면 기준 높이로, z=0을 강제하지 않는다. samples는 유효 깊이 표본 수다. 실패 시 reason을 확인하고 기본값 0 좌표를 사용하지 않는다.
- config/depth.yaml: RealSense ROS 드라이버의 16UC1은 0.001 m/단위이다. 기본 5×5 창에서 중심 깊이와 20 mm 이내인 유효 표본 5개 이상의 중앙값을 사용한다. 중심 깊이가 0이거나 0.1~4 m 밖이면 주변값으로 메우지 않는다. 단일 픽셀만 쓰려면 radius=0, min_samples=1로 시작한다.
- 정렬된 Depth와 동일 시각·frame_id·해상도의 CameraInfo K,D로 cv::undistortPoints를 적용한다. 정규화 좌표가 (xn, yn)이면 P_optical = Z × (xn, yn, 1), P_base = T_base_color_optical(stamp) × P_optical 이다. 최근 D435i 보정 상태, 해당 보정 세대, RGB-D 및 CameraInfo 유효 시간(기본 500 ms), 이미지 시각의 TF가 필요하다. 예전 JSON이나 최신 TF로 대체하지 않는다.
- Foxglove Image에 `/vision/xyz_preview/compressed`를 선택한다. 원본 D435i 영상 위의 십자선과 base XYZ를 확인할 수 있다. 실시간 위치는 pixel 파라미터로 변경한다. [-1,-1]은 영상 중심이다. 3D 패널 Fixed frame은 base, PointStamped는 `/vision/base_xyz`, 상태는 `/vision/xyz_status`다. 무효 상태에서는 새 좌표가 나오지 않으므로 마지막 표시값을 현재값으로 간주하지 않는다.

### 상판 근처 Depth 편향 보정

기본값은 활성화다. **재보정할 때 상판의 마커 사이 영역을 최대한 비워 둔다.** 넓은 얇은 판이나 매트를 덮으면 다른 면을 장착면으로 오인할 수 있다. 설치마다 D435i 보정이 유효해진 뒤 처음 15개의 유효 영상에서만 모델을 추정한다. 첫 수집 중, 표본 부족, 검증 실패 시에는 기존 필터 결과를 그대로 사용한다. 재학습은 상판을 비운 후 /calibration/recalibrate를 호출한다. 원본 RGB-D, CameraInfo, TF, 마커 좌표는 수정하지 않는다.

- D435i CameraInfo와 T_base_cam으로 광선과 z=0의 교점까지 예상되는 광축 깊이를 계산한다. 네 중심의 볼록 껍질 내부에서 4픽셀 간격으로 표본을 모으고 각 중심 반경 65 mm는 제외한다. 32픽셀 블록 중 약 1/4은 학습에 쓰지 않는다.
- 각 위치의 시간 중앙값과 예상값 차이를 50 mm 거리 구간별로 모은다. 편향이 3 × 1.4826 × MAD보다 크고 25 mm 이내인 구간만 중앙값 크기에서 MAD를 빼서 보수적으로 보정한다. 나머지는 0이다. 보정 대상 검증 표본의 절대 잔차 중앙값이 10% 이상 감소해야 적용한다. 같은 상판과 TF를 쓰므로 독립 실측 검증은 아니다.
- 측정 깊이에 따라 구간 사이를 보간하고 양 끝 근처에서는 감쇠한다. 장착면과의 높이 차이 15~30 mm에서 감쇠하며 30 mm 이상에서는 적용하지 않는다. 광선 방향으로 보정한 뒤 base XYZ를 다시 계산한다. 모든 점을 z=0으로 고정하지 않는다. 상판 근처 얇은 물체의 높이는 별도 검증해야 한다.
- /vision/xyz_status의 dZcam은 적용한 광축 깊이 변화량이다. RAW (learning)은 수집 중, RAW는 비활성 또는 검증 실패다. 서비스와 실시간 출력 모두 적용되며 optical.z도 보정된 값이다. 원래 동작은 config/depth.yaml에서 table_bias.enabled를 false로 설정한 뒤 재시작한다. 단일 픽셀 원본 비교 시에는 이 옵션도 끈다.

실측: ID 0 주변의 초기 50프레임에서 중앙 깊이는 약 1119 mm, 해당 픽셀의 예상 상판 깊이는 1136.5 mm였다. 마커 중심 60~100 mm 바깥도 약 21~25 mm 짧았다. 주된 관측 차이는 광축 깊이이며, 센서 자체·정렬·외부 보정·상판 평면 가정 각각의 기여는 분리하지 못했다. 해당 광선에서 가장 가까운 점도 기준점과 약 5.2 mm 거리였다.

최종 비교: 동일 설치의 별도 115프레임에서 처음 15개만 학습하고 남은 100개로 비교했다. 마커 0~3의 평균 3D 잔차(mm)는 각각 16.97→5.40, 11.84→11.84, 5.65→5.23, 2.35→2.35였다. 재기동 후에는 새로 검출한 ID 0 (367,122)에서 95회 평균 6.06 mm였다. 아래 명령은 Jetson 워크스페이스에서 당시 보정 YAML과 원본 16비트 PNG로 동일 프레임 비교를 재현한다. 다른 설치의 YAML을 섞지 않는다.

```bash
build/ur10_vision/check_depth_bias ../out/depth0_final/pose.yaml \
  src/ur10_vision/config/table_markers.yaml ../out/depth0_final/*.png
```

### 고정 마커 중심의 Depth 추정 (2026-12-15)

Marker 1의 초기 측정에서 중심 깊이는 818 mm, 같은 광선의 예상 상판 깊이는 828.6 mm였다. 중심 주변 20~40 mm 구역의 기울기 보정 후 깊이 차이 중앙값은 약 -2 mm였다. 넓은 거리 구간에 공통으로 적용할 만큼 일관된 편향이 없어 기존 거리별 보정은 이 지점에서 작동하지 않았다.

기본 설정에서 `table_bias.enabled`와 `table_bias.marker_ring`이 모두 켜져 있으면 거리별 보정의 학습 여부와 별개로 다음 처리를 한다.

- 기존 중심 Depth 검사를 통과하고 base 높이가 ±15 mm 이내이며 예상 투영점 근처인 경우에만 같은 시각 RGB에서 해당 ID를 재검출한다. 검출 중심과 질의점이 1.5 px 이내여야 한다.
- 광선과 상판의 교점 기준으로 마커 한 변의 25~45% 거리(80 mm 마커에서 20~36 mm)에 있는 Depth를 사용한다. 주변 광선과 중심 광선의 base Z 방향 성분 비율을 곱해 경사를 보상한다. 예상 상판 깊이에서 tolerance_m과 2 × marker_mad_m 중 작은 값(기본 12 mm) 이내인 표본만 사용한다.
- 40개 이상, 과반 유효, 사분면별 약 5% 이상, MAD 6 mm 이하를 요구한다. 중앙값이 기존 결과보다 예상 평면에 가까울 때만 질의 광선을 따라 XYZ를 다시 계산한다. 적용 시 /vision/xyz_status에 MARKER RING이 표시되고 PixelToBase의 samples는 사용한 주변 표본 수다. 조건 미달 시 기존 결과를 유지하므로 5 mm를 보장하지 않는다. 마커 위에 얇은 물체가 있어도 ID가 읽히는 경우에는 이 기능을 끈다.

재기동 후 (668,232)에서 /vision/base_xyz 163건의 Marker 1 기준 3D 잔차는 평균 1.38 mm, 최대 2.82 mm였다. 같은 시간대 원본 Depth 115장 중 앞 15장을 거리별 학습에 쓰고 뒤 100장에서 평균 11.01 → 1.43 mm, P95 2.22 mm, 최대 2.64 mm였다. 위 check_depth_bias 명령의 depth0_final을 marker1_final로 바꾸면 저장된 중심으로 비교할 수 있다. 재생은 RGB 재검출을 생략한다. 출력 순서는 원본 중심 필터, 거리별 보정, 마커 주변 추정이다. 이 값은 PnP에 사용한 점과 z=0 가정에 의존하는 잔차다. 일반 물체의 절대 정확도는 별도 실측해야 한다.

### XYZ 실기 점검 (편향 보정 전, 2026-12-15)

동일한 보정에 사용한 마커 중심을 정수 픽셀로 반올림한 뒤 저장된 robot_xy 및 z=0과 비교했다. 첫 조회에서 ID 0~3의 3D 거리 잔차는 각각 20.68, 7.05, 7.03, 0.74 mm였다. ID 0 (368,122)은 73회 평균 18.71 mm, 범위 16.75~20.68 mm였다. 평균 차이(계산−기준)는 XYZ 각각 -14.92, -8.23, +7.71 mm였다. 이는 재투영이나 광선-평면 교점 잔차와 달리 Depth 측정값을 사용한 결과다. 원인을 특정하거나 일괄 오프셋을 적용하지 않았다.

범위 밖 (848,480) 및 만료된 stamp_ns=1 요청은 거부됐다. 통합 launch 재기동 후 (424,240)의 한 표본은 Z_optical=0.834 m, XYZ_base=(-0.43657,-0.06085,0.00113) m였다. 실제 측정값은 장면·보정에 따라 변한다. **독립 정확도 검증은 미수행**이다. 로봇 동작에 사용하기 전에 별도의 실측점과 높이가 알려진 물체로 작업영역 전체를 검증해야 한다.

## 상판 물체 위치 추정 (object_localization_node)

`dual_camera.launch.xml`과 기본 `auto_calibration.launch.xml`이 함께 시작한다. 끄려면 `start_objects:=false`, 따로 실행하려면 `ros2 launch ur10_vision object_localization.launch.xml`을 쓴다. 조회 전용이며 로봇 명령을 발행하지 않는다. 물체 종류는 분류하지 않는다.

| Topic | 내용 |
|---|---|
| `/objects/preview/compressed` | 왼쪽 D435i, 오른쪽 C920. 노랑은 윤곽, 주황은 3D 상자, 빨간 십자는 중심, 초록은 C920에서 YOLO가 찾은 물체(`ur10_classifier`). 종류를 알면 이름, 모르면 `#내부번호 ?`로 표시. 내부 번호는 놓칠 때마다 올라가며 MuJoCo의 번호와 다르다 |
| `/objects/markers` | 3D 패널용 상자·장축·라벨 (Fixed frame `base`) |
| `/objects/detections` | ur10_vision/msg/TabletopObjects. pose, size, yaw_deg, height_m, top_z_m, table_z_m, views, view_gap_mm |
| `/objects/status` | YAML 상태와 처리 시간 |

- 마커 네 개가 이루는 사각형과 바깥 20 mm까지가 검출 영역이다. Depth가 주변 상판보다 10 mm 이상 높은 영역을 후보로 잡는다. 각 RGB에서 GrabCut으로 윤곽을 구하고, 높이의 1/4·1/2·3/4 평면에 투영했을 때 두 카메라 모두에 들어가는 영역으로 중심 XY, 크기, yaw를 계산한다.
- height는 물체 윤곽 안 Depth의 상위 5% 지점과 주변 상판 중앙값의 차이다. pose의 Z는 장착면 z=0에서 height/2이다. top_z_m과 table_z_m은 보정하지 않은 측정값이다. yaw는 장축 방향이며 180° 모호성이 있어 -90~90°로 표시한다. 앞뒤는 구분하지 않는다.
- C920 보정이 무효이거나 두 윤곽이 맞지 않으면 D435i만 사용하고 views가 1이 된다. 이때 시선 방향 크기와 중심 오차가 커진다. D435i 보정이 무효이면 좌표를 발행하지 않는다.
- view_gap_mm은 같은 높이에서 두 카메라가 각각 구한 중심의 거리다. 정확도 자체는 아니지만 커지면 좌표를 신뢰하지 않는다.
- 오검출 방지: 후보 안쪽 깊이의 절반(`min_fill`) 이상이 실제로 솟아 있어야 하고, 높이 20 mm(`marker_height_m`) 미만인데 그 자리의 ArUco 마커가 그대로 읽히면 버린다(위에 물체가 있으면 읽히지 않는다). 연속 4프레임(`confirm_frames`) 검출되어야 발행한다. 깊이 잡음 자체를 없애는 것은 아니며 종류는 여전히 구분하지 않는다. 두께 12 mm 미만인 물체(웨이퍼, 캘리퍼 등)는 이 방식으로 검출할 수 없다.
- 윤곽 계산(GrabCut)이 처리 시간의 대부분이므로, 물체 주변 영상이 변하지 않으면 최대 15프레임(C920은 20) 동안 이전 윤곽을 다시 쓴다. 깊이와 높이는 매 프레임 새로 잰다. 2026-12-16 정지한 마우스 기준 처리 시간 약 250 → 40~70 ms, 발행 3.8 → 7.7 Hz. 움직이는 물체는 매번 계산하므로 이전과 같은 속도다.
- `/objects/status`의 `stamp_ns`와 `box_px`(D435i 영상의 x y w h)는 종류 확인 노드(`ur10_classifier`)가 쓴다.
- 8 mm 이내 변화는 평활화하고 그보다 크게 움직이면 바로 따라간다. 높이 12 mm 미만, 150 mm 초과, 한 변 20 mm 미만, 300 mm 초과는 제외한다. 설정은 config/objects.yaml에 있다.
- 새 메시지 타입을 빌드한 뒤에는 foxglove_bridge를 재시작해야 `/objects/detections`가 전달된다. 나머지 세 토픽은 표준 타입이라 영향을 받지 않는다.

실기 기록(2026-12-15): 정지한 검정 마우스 60초 292건에서 모두 1개만 검출, 모두 두 카메라 사용, ID 변경 0회. 평균 중심 (-484.1, -159.6) mm, 크기 98.3×58.6 mm, 높이 28.3 mm, yaw -39.9°. 표준편차는 X 0.27, Y 0.08, 높이 0.48 mm, yaw 0.25°였다. 평활화 후의 반복성이지 절대 정확도가 아니다. view_gap은 평균 8.6 mm였다. 합성 110×60×40 mm 상자 테스트의 허용치는 중심 XY 8 mm, 크기 25 mm이다. 실제 치수와 이동 중 추종은 검증하지 않았다.

## Foxglove가 밀릴 때

2026-12-15 측정: Jetson Wi-Fi 송신이 초당 약 16 MB로 포화돼 있었다. 열린 채 남아 있던 Docker 뷰어 탭이 9.1 MB/s, 비압축 Depth(원래 속도 약 12 MB/s)를 포함한 Foxglove가 6.6 MB/s였다.

- `dual_camera.launch.xml`은 원본 Image, theora, zstd, CameraPair, SyncedRgbd를 브리지에서 제외한다. ROS 토픽 자체는 Jetson에 그대로 있다. Image 패널에는 `/compressed`를, Depth는 `/camera_sync/rgbd_preview/compressed`를 선택한다. 3D 패널의 원본 Depth 표시는 사용할 수 없다. 전부 열려면 `foxglove_topics:="['.*']"`를 붙인다.
- 컬러 영상의 `/compressedDepth`와 Depth 영상의 `/compressed`도 제외한다. 구독하면 `16UC1 is not a color format` 또는 `Compression requires single-channel` 에러가 프레임마다 반복된다. 카메라 고장이 아니다.
- D435i가 `RealSense Node Is Up!` 이후 `WAITING_FOR_CAMERA no fresh images`에 머물면 드라이버 CPU를 확인한다. 2026-12-15에는 Foxglove가 `/camera/camera/depth/image_rect_raw/compressedDepth`를 구독하자 드라이버 스레드 하나가 PNG 압축으로 100%가 되어 컬러와 정렬 Depth가 0 Hz였다. 이 토픽은 브리지에서 제외하고 정렬 Depth의 png_level은 3에서 1로 낮췄다.
- 브리지 대기열은 1024개에서 32개로 줄여 밀린 메시지를 오래 쌓지 않는다. 미리보기와 카메라 JPEG 품질은 75이다 (config/camera_jpeg.yaml, objects.yaml, sync.yaml, depth.yaml).
- object_localization_node는 타이머 대신 RGB-D 도착 즉시 처리한다. 자세는 최신 TF를 쓰되, 보정 시점 이후이고 max_age_ms 이내인 것만 허용한다.

## 기준과 검증

- MuJoCo ur10_cb3.xml의 world 및 workspace.xml의 설치면 원점은 UR 제어기 base이다. calibrate_extrinsic.py는 측정 시 관절 상태로 계산한 tool0 XY만 썼다. ROS ur_description의 base_link → base는 같은 원점에 yaw π이다. 이 패키지는 그 고정 관절을 발행하지 않는다. UR TF가 없는 Jetson에서는 base를 루트로 쓴다.
- table_markers.yaml의 fit은 camera_extrinsic.json의 robot_xy만 옮긴 것이다. z=0은 장착면과 마커 면이 같다는 가정이다. 종이 두께, 상판 단차, 수동 조그 오차, 카메라의 초점·왜곡 편향은 반복으로 제거되지 않는다. 기존 C920의 37뷰 ChArUco RMS 0.268 px는 렌즈 보정값이지 외부 보정 정확도가 아니다.
- 기존 IPPE(3점일 때 SQPnP) + LM, 대각선 교점, 평면 역투영 방식은 유지하되 네 점 모두를 요구한다. DICT_4X4_50의 80 mm 마커는 중심만 사용한다. 방향을 모르는 모서리의 3D 좌표를 만들지 않는다. 서브픽셀 코너에서 왜곡을 먼저 제거하고 교점을 원래 영상으로 재투영한다. 중복 ID와 짧은 변을 거부하며 검출 누락 시 세로 확대 영상에서 추가 검출한다.
- 각 카메라별 IPPE 후보를 LM으로 다듬고 양의 깊이, 높이, 거리, 하향 광축, 구분되지 않는 복수해와 잔차를 검사한다. 프레임별 중앙값과 멀어진 관측을 제외하고 기본 30개 유효 프레임을 모은다. 동일한 고정 3D 점에 대한 영상 평균을 다시 최적화한다. 이는 등가중 제곱 재투영 비용에서 자세와 무관한 상수만 뺀 것과 같다. 회전 행렬은 평균하지 않는다.
- translation_std_mm은 카메라 원점의 평균으로부터 3D RMS 산포, max_rotation_deg는 최종 자세 대비 프레임별 회전각 최댓값이다. fit_table_mm은 역왜곡 광선과 z=0 교점의 XY 잔차다. 이 값과 fit_reprojection_px는 **학습에 쓴 네 점의 잔차**다. 실제 절대 위치 정확도와 다르다.
- 독립 검증을 하려면 validation을 빈 매핑 대신 `{4: [실측X, 실측Y, 실측Z]}` 형태의 별도 ID와 실측 m 좌표로 바꾼다. 두 카메라에 함께 보이도록 한다. 해당 점은 PnP에 넣지 않고 알려진 Z 평면상 XY 오차를 별도로 검사한다. 누락 시 보정을 확정하지 않는다. 비어 있으면 NOT_PERFORMED이고 깊이축의 절대 정확도는 별도로 실측해야 한다.

## Foxglove와 후속 노드

Debug Image 왼쪽 아래의 Optical / base는 각 카메라 optical 축을 base 기준으로 그린 등각도이다. X는 빨강, Y는 초록, Z는 파랑이다.

Mac에서 기존 터널이 없을 때만 `ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 cmcjetson`을 연다. Foxglove는 `ws://localhost:8765`로 연결한다.

- Image 패널 두 개: `/calibration/c920/debug_image/compressed`, `/calibration/d435i/debug_image/compressed`. 노랑은 관측, 자홍은 재투영, 빨간 선은 차이이다. 마커 평균 위치의 RGB 화살표는 base 축 방향이다. 3D 패널은 Fixed frame을 base로 설정하고 Transforms에서 카메라 축과 `/calibration/markers`를 켠다.
- Raw Messages: `/calibration/status` (std_msgs/String, YAML). Plot: `/calibration/{c920,d435i}/reprojection_error` (Float64, RMS px, 수집 중에는 단일 프레임). 입력은 raw + CameraInfo, Reliable depth 1 (Best Effort 발행자라면 calibration.yaml에서 reliable_inputs: false)이다. debug_hz는 최대 발행률이며 완료 후 monitor_hz로 검출을 제한한다. 외부에서는 raw 영상 대신 compressed만 선택한다.
- 카메라별 `/calibration/{c920,d435i}/valid`와 두 카메라의 AND인 `/calibration/valid`는 Bool heartbeat이다. **valid가 false이거나 heartbeat가 끊기면 사용을 중단한다.** 소비자는 상태 stamp와 TF의 최신성을 함께 확인한다(기본 10 Hz에서 예: 0.5초 이내). 재보정 후에는 calibrated_ros_ns 이전 이미지와 이전 세대의 TF를 폐기한다. TF 캐시의 latest나 보관 파일만으로 유효성을 판단하지 않는다.
- T_target_source는 source 좌표를 target으로 옮긴다. OpenCV T_cam_base를 역변환하여 T_base_cam을 얻는다. 동적 TF는 base → c920_optical_frame 및 base → camera_link만 발행한다. 후자는 T_base_color × lookupTransform(color_optical, camera_link)이다. 드라이버의 camera_link → … → color/depth optical을 재사용한다. 상대 변환은 inverse(T_base_c920) × T_base_color이다. 이미 같은 child를 발행하는 노드가 감지되면 해당 출력을 막는다. 중복 발행을 해소하고 재시작한다.
- 보정이 끝난 뒤에는 기준 마커가 `min_visible`개(기본 2) 이상 제자리에 보이면 나머지가 가려져도 계속 유효하다. 그보다 적게 보이는 상태가 occlusion_timeout_s(8초)를 넘으면 재보정한다. 노드를 다시 시작했을 때 네 개가 모두 보이지 않으면, 저장된 최근 보정 10개 중 지금 보이는 마커 2개 이상과 `restore_px`(2 px) 안에서 `restore_frames`(15)번 연속 일치하는 것을 되살린다(`restored, camera has not moved`). **카메라를 옮겼다면 일치하지 않으므로** 네 개가 모두 보이게 팔을 치워야 한다. 마커 종이를 다시 붙였을 때도 네 개를 모두 보이게 해 새로 보정한다. 두 점 이상이 이동하면 판정 중 valid를 내린다. 연속 이동, 장시간 미검출, 입력 단절, K/D 변경 시 재수집한다. Static TF는 철회할 수 없으므로 쓰지 않는다. 실제 이동 검사는 두 삼각대 중 하나를 옮긴 뒤 해당 valid와 samples만 초기화되는지 확인한다.
- 기본 `~/.ros/ur10_vision/`의 카메라별 시간 표시 YAML은 성공 및 무효화 시점의 이력이고 pair 파일은 두 카메라가 유효해진 시점의 상대 변환이다. 노드 재시작 시에는 위의 복원에만 쓴다. ROS 시각은 ns, 길이는 m(오차는 mm), quaternion은 xyzw이다. 영상 시각 차이는 processing_ms에 포함되지 않는다. 정적 보정은 비동기이며 움직이는 대상 융합에는 카메라별 timestamp 지연 보정 및 시간 동기화가 추가로 필요하다.

## 실기 기록 (2026-12-15)

Jetson Jazzy에서 실행 중이던 세 노드를 그대로 두고 calibration만 실행했다. 네 입력 모두 Reliable/Volatile이고 C920은 yuv422_yuy2, D435i는 rgb8이었다. 최종 Release 빌드는 Ubuntu OpenCV 4.6 한 버전만 연결했다. 합성 GTest 11개 통과, colcon 집계는 CTest 묶음까지 12개다.

- 재보정 후 각 30프레임. C920: 평균/RMS/최대 3.02/3.17/4.24 px, ID 순 평면 잔차 6.20/6.04/2.41/2.45 mm, 위치 산포 0.26 mm, 최대 회전 편차 0.047°. D435i: 1.58/1.73/2.63 px, 4.97/2.00/2.27/0.68 mm, 0.80 mm, 0.129°. **독립 검증 미수행**. 이 산포는 한 수집 구간 내 수치로, 삼각대를 다시 설치했을 때의 정확도가 아니다.
- 양쪽 compressed Debug Image, MarkerArray 네 점, Trigger 초기화·재수렴, base → 두 RGB 및 depth optical, C920 → D435i TF 조회를 확인했다. 상대 translation은 C920 optical 기준 [0.474, -0.091, 0.368] m였다. 영상 timestamp 기준 입력 나이는 상태 샘플에서 각각 약 941/118 ms였다. 이 차이를 그대로 센서 간 동기화 보정 상수로 쓰지 않는다.
- 개발 중 C920 입력을 image_transport republish를 거쳐 테스트용 토픽으로 remap하고 중계만 중단했다. C920은 WAITING_FOR_CAMERA, D435i는 CALIBRATED를 유지했고, 중계 복구 후 C920도 재수렴했다. 실제 USB 분리와 동일한 시험은 아니다.
- 전체 launch는 장치 중복 점유를 피하려 인자 해석만 확인했다. 다음 점검 때 기존 드라이버를 정상 종료한 후 전체 실행 명령을 사용한다. ROS UR 드라이버와 동일 그래프에서 base_link → base TF 실측, 물리적 삼각대 이동 감시 및 독립 실측점 시험은 별도로 남아 있다. UR 모델상 base 관계는 ur_description의 base_link-base_fixed_joint로 대조했다.
