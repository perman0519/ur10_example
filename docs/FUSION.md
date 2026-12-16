# 두 카메라를 이용한 위치 측정

## 분석과 설계
1. 이 브랜치는 Ubuntu 직접 실행판이다. linux/calibrate_camera.py는 ChArUco로 초점거리와 방사 왜곡을 구한다(저장된 C920 1280×720, RMS 0.268 px). calibrate_extrinsic.py는 UDP 관절 상태와 MuJoCo 순기구학으로 측정한 기준점과 DICT_4X4_50 중심으로 IPPE와 LM을 적용한다. ros/start_driver.sh 및 ur_udp_bridge.py가 UR 드라이버와 상태 9870, 명령 9871을 중계한다. mujoco_control.py는 인식 JSON 9872에서 물체를 선택하고 IK, 충돌, 높이, 사용자 확인을 처리한다. 브리지는 준비 상태, 시작점, 관절 범위와 속도를 검사한다. Gazebo 경로는 별도다.
2. 기존 외부 보정의 image_xy 중 1280×720 밖의 값이 있다. 저장된 기준점 역투영 오차도 최대 7 mm이고 같은 점으로 평가했다. 기존 자세를 재사용하지 않는다. YOLO 윤곽을 고정 높이 평면으로 역투영하면 옆면과 높이 오차가 XY에 전파된다.
3. models 아래 원본을 유지하고 robot_xy만 별도 복사한다. linux/vision_yolo.py의 클래스, 높이, 최소사각형 함수를 재사용한다. MuJoCo 의존성은 Robot 생성 시 로드한다.
4. Jetson Python에서 정렬 깊이를 직접 역투영한다. 전체 포인트 클라우드 전송을 피하고 RGB와 같은 픽셀을 사용한다. 시점이 다른 C920의 마스크로 군집을 선택한다. PCA는 한쪽에 몰린 표본에 민감하므로 평평한 윗면의 최소면적 사각형을 우선한다.
5. C920 → /c920/{image_raw,camera_info}, 드라이버 → /camera/camera/{color,aligned_depth_to_color} → fusion → /fusion/result 및 선택적 디버그. T_A_B는 B에서 A로 변환한다. base → c920_optical, base → camera_color_optical_frame(드라이버 TF와 충돌 방지를 위해 별칭 사용). 두 카메라 사이는 inv(T_base_c920) @ T_base_d435i_color.
6. ros/fusion 아래 c920.py, core.py, node.py, benchmark.py, test_core.py와 설정을 추가한다. linux/vision_packet.py와 mujoco_control.py에 신규 인식 패킷의 유효성 검사를 추가한다. 기존 명령 송신과 실행 조건은 유지한다.
7. 영상과 시각 확인 → 다중 프레임 보정 → 평면과 군집 → 투영 및 안정화 → 모드와 UDP → 시각화 → 반복 평가 순으로 검증한다.
8. 기울기에는 평면 법선 거리, 가림에는 가시점 검사와 모호한 대응 거절, 삼각대 이동에는 재보정을 적용한다. 마커 도안은 80 mm이나 설치 방향과 실제 인쇄 크기가 확인되지 않아 대각선 교점만 사용한다. 독립 검증점이 없으면 관찰 전용이다.

## Jetson에서 준비

프로젝트 루트에서 실행한다. 기존 ROS 드라이버가 동작하면 그대로 둔다. Jetson Linux R39.2.2, arm64 Python 3.12, CUDA 13.2 기준이다. 모델과 가상환경은 Git 추적에서 제외된다. 이미 설치한 장비에서는 다음 설치 단계를 생략한다.

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv-fusion
source .venv-fusion/bin/activate
python -m pip install -r ros/fusion/requirements.txt
mkdir -p models/yolo
curl -fL https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11s-seg.pt -o models/yolo/yolo11s-seg.pt
echo "1caa81c0195412efa411b632bcfb8c184939dddb6ae41f6a80c41b211ff257c3  models/yolo/yolo11s-seg.pt" | sha256sum -c -
python ros/fusion/check_model.py --device 0
```

ROS 패키지는 cv_bridge, sensor_msgs_py, tf2_ros, visualization_msgs, realsense2_camera를 사용한다. Jetson의 각 터미널에서 먼저 환경을 불러온다.

```bash
cd ~/ur10_example
source /opt/ros/jazzy/setup.bash
source .venv-fusion/bin/activate
export OPENBLAS_NUM_THREADS=1
```

### 1. 센서 켜기

터미널 A에서 기존 노드와 토픽을 확인한다. 아래 launch는 기존 노드가 없을 때만 실행한다. 장치를 교체했다면 실제 일련번호를 사용한다.

```bash
ls -l /dev/v4l/by-id
ros2 node list
ros2 param list /camera/camera | grep pointcloud
ros2 topic echo /camera/camera/color/camera_info --once
# 드라이버가 정지된 경우에만 실행
ros2 launch realsense2_camera rs_launch.py serial_no:=_229423060029 align_depth.enable:=true rgb_camera.color_profile:=640x480x15 depth_module.depth_profile:=848x480x15
```

실측 노드에는 pointcloud__neon_.enable이 선언돼 있었다. 이 파이프라인은 드라이버의 points 발행을 요구하지 않는다. USB 재연결은 RealSense 드라이버에 맡긴다. 드라이버 자체가 종료되면 위 launch를 다시 실행한다. C920은 터미널 B에서 시작한다.

```bash
python ros/fusion/c920.py
```

C920은 by-id의 index0을 기본으로 매초 재시도한다. 경로가 다르면 `--ros-args -p device:=/dev/v4l/by-id/실제경로`로 바꾼다. 같은 모델이 여러 대면 by-path 또는 고정 udev 링크를 사용한다. 초점과 화각을 렌즈 보정 당시와 맞춘다. 1280×720이 아니면 발행하지 않는다. V4L2 버퍼 시각을 ROS 시각으로 옮기며 시각을 제공하지 않는 장치에서는 수신 시각을 사용한다.

### 2. 검증점과 삼각대

초기에는 양쪽에서 ID 0~3을 차례로라도 확인한다. 로봇팔이 한쪽을 가리는 경우 아래 가림 대응 절차를 참고한다. ros/fusion/setup.json의 robot_xy는 기존 측정값이며 각 중심은 base z=0을 가정한다. 추가 고정 마커의 중심을 독립적으로 실측해 checks에 ID 문자열을 키로 [X,Y,Z]를 m 단위로 입력한다. 0~3이나 이동 물체의 마커를 재사용하지 않는다. 최소 한 점, 가능하면 여러 위치를 사용한다. 빈 설정은 미검증 상태다. roi와 exclude는 각각 base 축 정렬 상자 [최솟값,최댓값]과 제외 상자의 목록이다. 설치에 맞게 수정 후 재시작한다.

터미널 C에서 다음 명령으로 먼저 확인한다.

```bash
python ros/fusion/node.py sensor_fusion --calibrate --debug
```

터미널 D에서 결과를 확인한다.

```bash
ros2 topic echo /fusion/result --field data
```

ids가 모자라면 시야와 반사, 인쇄 방향, 초점을 확인한다. 8프레임의 중앙값으로 IPPE 후보를 비교하고 카메라가 작업대 위에서 내려다보는 해를 LM으로 보정한다. 후보 RMS 차이가 0.3 px 미만이면 거절한다. 기준점 이동 2 px 초과, 최대 재투영 오차 5 px 초과, 기준점 2개 미만, 렌즈 변경, 입력 만료 시 재보정한다. 검증점은 실측 z 평면으로 역투영하여 최대 거리 5 mm 이하이고 현재 기준점 3개 이상, 최대 재투영 오차 3 px 이하일 때 verified가 된다. 이 검사는 물체 정확도를 보장하지 않는다. out/fusion/{c920,d435i_color}.json은 마지막 보정 스냅샷이다. 실행할 때마다 다시 계산한다. 현재 유효성은 result에서만 읽는다.

### 3. 인식

보정 확인 프로세스를 종료하고 터미널 C에서 다음 중 하나만 실행한다. webcam_only는 C920만, realsense_only는 RealSense만 필요하다.

```bash
python ros/fusion/node.py webcam_only --device 0
python ros/fusion/node.py realsense_only
python ros/fusion/node.py sensor_fusion --device 0 --debug
```

GPU 번호 0, CPU는 cpu, Mac에서 모델만 점검할 때는 mps를 사용한다. 지연이 크면 --imgsz 320으로 비교한다. 입력 QoS는 best effort, keep last 2이고 스트림별 최근 5개에서 최대 55 ms 이내로 짝을 맞춘다. 가장 오래된 입력 시각에서 0.6초를 넘긴 결과는 폐기한다. 정지 물체 전용이며 하드웨어 동기는 아니다.

## Mac에서 확인

기존 Foxglove Bridge 연결을 사용한다. SSH 터널이 필요하면 Mac 터미널에서 다음을 실행하고 Foxglove의 WebSocket 연결을 ws://localhost:8765로 설정한다.

```bash
ssh -N -L 8765:127.0.0.1:8765 cmcjetson@10.61.5.14
# 별도 터미널에서 결과만 보기
ssh cmcjetson@10.61.5.14 'source /opt/ros/jazzy/setup.bash && ros2 topic echo /fusion/result --field data'
```

Mac의 Docker ROS와 MuJoCo를 실행할 필요가 없다. Foxglove의 3D 기준 프레임은 base다. /tf에서 fusion_c920_optical과 fusion_d435i_color_optical을 확인한다. /fusion/markers에는 상자와 중심, 윗면 XYZ와 장축 Yaw가 표시된다. /fusion/result는 std_msgs/String JSON이다. px, check_m, skew, latency(초), fps를 확인한다. raw 영상은 Jetson 내부에서 확인하고 Mac에서는 필요한 패널만 구독한다.

| 목적 | 토픽 |
|---|---|
| 원본 | /c920/image_raw, /camera/camera/color/image_raw/compressed |
| 정렬 깊이 | /camera/camera/aligned_depth_to_color/image_raw |
| --debug 마커 | /fusion/c920/compressed, /fusion/d435i_color/compressed |
| --debug YOLO | /fusion/segmentation/compressed |
| --debug 평면과 군집 | /fusion/table, /fusion/filtered, /fusion/object_0 등 |

--calibrate는 YOLO와 물체 처리를 생략한다. 디버그 포인트는 매 프레임 순번이며 영구 ID가 아니다. 표시 수명을 짧게 설정한다.

## 결과의 의미와 제약

- 기존과 같이 t와 objects를 사용한다. x,y,z는 윗면 중심(top), yaw는 base XY 장변 방향(rad, π 주기), length와 width는 작업대에 평행한 좌표계에서 맞춘 윗면의 장변과 단변이다. height는 평면 법선 거리, bottom은 윗면 중심의 평면 수선 발, center는 두 점의 중점이다. 실제 질량 중심과 다를 수 있다. webcam_only는 기존 클래스별 높이를 적용한다. realsense_only는 분류가 없어 name은 object, conf는 1로 채운다. 다른 두 모드의 conf는 YOLO 점수다.
- depth는 16UC1 mm 또는 32FC1 m를 받는다. RGB 광학계의 정렬 깊이로 역투영한다. 깊이 0, 음수, 비유한 값, ROI 밖, 제외 상자를 제거한다. RANSAC과 최소제곱 평면(n·p=d), 평면 위 6 mm 초과, 8개 이웃의 평균 거리 기반 이상점 제거, 반경 13 mm 연결 군집을 사용한다. 높이 97백분위 주변 5 mm 띠로 사각형을 맞춘다. 얇은 물체, 투명체, 곡면, 불완전한 윗면, 붙어 있는 물체, 심한 경사에서는 치수와 방향이 편향될 수 있다. 상자는 추정한 평면 법선을 따라 기울어진다.
- 융합은 C920 광학계로 투영하고 근처 최소 깊이로 가시점을 추정한다. 가시점의 60% 이상을 포함하는 단일 마스크를 요구한다. 다른 후보와 40% 넘게 겹치면 제외한다. 전체 군집의 윗면을 사용하므로 마스크로 잘린 가장자리의 영향을 줄인다. D435i에 안 보이는 가림막은 판정할 수 없다. C920은 군집 선택과 분류에 기여하고 두 모드가 같은 군집을 선택하면 깊이 좌표는 같다. 정확도 개선은 보장되지 않는다.
- pose_confidence는 분류 점수, 마스크 대응 비율, 윗면 표본 수를 조합한 경험값이다. 장단비 1.12 이하는 yaw_valid가 거짓이다. 이전 프레임의 같은 클래스에서 6 mm 이내, 장축 차이 약 0.12 rad 이내인 유일한 후보만 평균한다. 미검출 시 이전 좌표를 출력하지 않는다.
- 구조물과 고정 자세의 팔은 exclude로 잘라낸다. 움직이는 팔은 자동 제거하지 않는다. 측정 중 로봇은 ROI 밖에 정지시킨다. 향후 시간 동기화한 관절 상태와 링크 메시 투영으로 제외할 수 있다.
- 기본 UDP는 꺼져 있다. 별도 관찰용 수신기에만 `--udp 수신기IP`로 UDP 9872를 보낼 수 있다. 독립 검증 통과, pose_confidence 0.6 이상, yaw_valid일 때만 objects에 포함한다. ROS에는 preview도 표시한다. 이 브랜치의 MuJoCo는 127.0.0.1:9872에서 수신한다. 신규 패킷은 수신 시 보정과 시각을 재검사하고 빈 결과에서는 표적을 비운다. 기존 Mac 수신기에는 이 검사가 없을 수 있다. 실제 제어와 함께 실행하지 않는다. 이 경로에는 9871 송신, 프로그램 시작, 사용자 확인 대체 기능이 없다.

## 반복 평가

서로 다른 20개 이상의 위치에서 물체 하나를 고정한다. 설치 마커나 추정값에서 역산하지 않고 독립 계측한 윗면 중심과 장축을 truth.csv에 기록한다. 헤더는 `id,x,y,z,yaw`, 단위는 m와 rad다. 각 위치에서 물체와 조명, 초점, ROI를 유지한 채 세 모드를 번갈아 실행한다. 모델이 예열되고 검증점이 통과한 뒤 터미널 D에서 현재 모드와 일치하는 줄만 실행한다.

```bash
mkdir -p out
python ros/fusion/benchmark.py out/run.jsonl --truth truth.csv --id P01 --mode webcam_only -n 30
python ros/fusion/benchmark.py out/run.jsonl --truth truth.csv --id P01 --mode realsense_only -n 30
python ros/fusion/benchmark.py out/run.jsonl --truth truth.csv --id P01 --mode sensor_fusion -n 30
python ros/fusion/benchmark.py out/run.jsonl
```

P02부터 P20 이상까지 반복한다. 파일은 누적된다. 매 시도에 물체가 정확히 하나인 ok 패킷만 검출 성공이다. 시간 초과, 복수 검출, 미검출도 기록한다. verified 비율이 낮은 데이터는 진단용으로만 본다. 성공 표본에 대해 축별 편향, MAE, RMSE, 최댓값, P95, 위치별 반복 표준편차, π 대칭 Yaw 절대 오차, 촬영부터 기록 수신까지 지연을 계산한다. CPU는 시스템 사용률, GPU는 Jetson sysfs 사용률(없으면 누락), memory는 프로세스 RSS 바이트다. 원시 JSONL로 위치별 편향, 깊이 유효성, 검출 실패와 지연을 함께 비교한다. 데이터셋별 동일 표본 수와 위치를 확인한다. XY와 Z 5 mm, 반복 2 mm, 방향 3°는 개발 목표다.

Jetson에서 원본을 로컬 기록하려면 다음과 같이 한다.

```bash
ros2 bag record -o out/P01 /c920/image_raw /c920/camera_info /camera/camera/color/image_raw /camera/camera/color/camera_info /camera/camera/aligned_depth_to_color/image_raw
# 재생 시 실제 카메라와 분리된 ROS_DOMAIN_ID를 모든 재생 터미널에서 사용
export ROS_DOMAIN_ID=107
ros2 bag play out/P01 --clock
# 별도 터미널에서 같은 도메인으로 관찰
ROS_DOMAIN_ID=107 python ros/fusion/node.py sensor_fusion --device 0 --ros-args -p use_sim_time:=true
```

재생 시 벽시계 수신 지연은 비교하지 않는다. 실시간 테스트와 별도 파일로 관리한다. 하드웨어 없이 합성 검증하는 명령은 다음과 같다.

```bash
ROS_DOMAIN_ID=107 python -m unittest discover -s ros/fusion -v
```

## 확인한 API

[ROS 2 Jazzy QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst), [RealSense ROS 드라이버](https://github.com/realsenseai/realsense-ros/blob/ros2-master/README.md), [OpenCV calib3d](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html), [Jetson용 Ultralytics](https://docs.ultralytics.com/guides/nvidia-jetson/)를 참고했다. RealSense 파라미터는 장비의 ros2 param list를 우선한다.

## 로봇팔에 마커가 가려질 때

1. 두 카메라를 고정한다. --calibrate --debug로 확인하면 카메라별 ids, stable_ids, method, per_id_px와 rms_px가 표시된다. 보정 확인 전용 노드를 종료하면 수집 이력이 사라진다. 실제 측정은 --calibrate를 빼고 실행한 프로세스 안에서 기준점을 수집한다.
2. 각 ID가 최근 12초 동안 같은 위치에서 8회 이상 검출되면 IPPE 입력으로 사용한다. 동시에 네 개가 다 보일 필요는 없다. 수집 중 연속으로 두 개 이상 보여야 한다. 기준점이 바뀔 때 같은 마커가 겹쳐 보이도록 유지한다. 카메라를 옮겼다면 재시작한다.
3. D435i는 3개만 안정적으로 보이면 각 중심 9×9 정렬 깊이의 중앙값을 역투영하고 SVD로 강체 변환을 구한다(depth3). 표본 30개 미만, 깊이 P90−P10이 25 mm 초과, 3D 잔차가 10 mm 초과이면 거절한다. 네 점이 모이면 IPPE로 전환한다. 처음부터 C920에 두 점만 보이면 새 자세를 결정할 수 없다.
4. 이미 구한 자세에서 두 점만 보이면 preview로 제한한다. 3~5 px 오차도 preview다. 실측한 추가 고정 기준점을 더 설치할 수 있으면 robot_xy에 추가하고 별도 검증점은 checks에 둔다. 현재 IPPE 초기화는 robot_xy에 등록한 모든 ID의 이력이 필요하므로 상시 가려지는 점을 대체할 때는 보이는 비공선 네 점을 등록한다.
5. 카메라에 0~3이 모두 보이는데 ID 0만 오차가 크면 해당 중심의 실측 좌표, 테이블 평면과의 높이 차이, 부착 상태와 렌즈 보정을 점검한다. 이 오차만으로 특정 마커의 측정값이 틀렸다고 단정할 수 없다.

## 장비에서 확인한 범위

- 현재 Jetson의 실시간 RGB는 848×480이었다. C920 1280×720과 RGB, 정렬 깊이를 동기화했다. C920 발행 프로세스를 정지하고 재시작하면 대기 후 복귀했다. 물리 USB 재연결, Mac UI 및 로봇 실행은 시험하지 않았다.
- PyTorch 2.15.0+cu132, torchvision 0.29.2+cu132, Ultralytics 8.4.237에서 예제 640 입력으로 cuda:0 마스크 5개를 확인했다. 실제 영상에서도 --debug의 segmentation 발행을 확인했다. 예제 추론 시간은 전체 파이프라인 성능이 아니다.
- 로봇팔 위치에 따라 가려지는 마커가 달랐다. D435i에서 네 점 IPPE로 평면과 군집을 실제로 추정했다. 한 표본의 최대 재투영 오차는 3.75 px로 preview 상태였다. 검증점 실측값과 20개 위치의 독립 정답은 아직 없으므로 실측 오차와 개선 여부는 미확정이다.

### 두 카메라 동시 실행 기록

로봇팔 위치 조정 후 320 입력 디버그 세션의 48개 결과에서 양쪽 모두 0~3을 검출했다. 한 표본의 최대 재투영 오차는 C920 3.35 px, D435i 3.77 px였다. 이후 640 입력, GPU 0, 디버그 끔으로 약 20초간 구독한 결과는 총 61개였다. 처리 완료 36개 중 35개에서 물체가 출력됐다. 나머지 상태는 보정 22개, 시간 초과 2개, 입력 대기 1개였다. 처리 완료 표본의 촬영부터 발행 준비까지 지연 중앙값은 0.494초였다. /fusion/result의 diagnostics에서 classes, masks, clusters, matches를 비교할 수 있다.

한 마우스 후보의 윗면 중심은 (-0.4280, -0.1433, 0.0276) m, 높이는 0.0265 m, 장축은 -0.557 rad였다. 이 표본은 calibration_valid=false이고 pose_confidence가 0.575였다. 실제 물체 치수 및 정답과 비교하지 않았으므로 제어 목표로 사용할 수 없다. 처리 완료 표본만의 검출 비율을 벤치마크 성공률로 해석하지 않는다.
