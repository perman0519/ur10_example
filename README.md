# UR10 CB3 ↔ Jetson (ROS 2 Jazzy) ↔ MacBook (MuJoCo)

로봇과 카메라는 모두 Jetson에 연결되어 있고, 맥의 MuJoCo는 SSH 터널 하나(8765)로 Jetson과 통신합니다. **맥에는 로봇 랜선도 Docker도 필요 없습니다.**

```
[UR10 CB3 192.168.0.100] ──랜선── [Jetson 랜 192.168.0.20]
                                    ├─ run_robot.sh: ur_robot_driver + ur10_bridge (명령 검사)
                                    ├─ ur10_vision: 카메라, 물체 검출
                                    └─ foxglove_bridge 127.0.0.1:8765
                                              │ SSH 터널 (Wi-Fi)
[MacBook] mujoco_control / mujoco_mirror (C++) ┘  ← /mujoco/state, /objects/detections   → /mujoco/command
```

| 항목 | 값 |
|---|---|
| 로봇 | UR10 CB3, URSoftware 3.15.7 |
| 로봇 IP | 192.168.0.100 / 255.255.255.0 |
| Jetson 로봇 쪽 랜 IP | 192.168.0.20 / 255.255.255.0 (`nmcli` 연결 이름 `ur10-robot`) |
| 펜던트 External Control | Host IP `192.168.0.20`, Port `32002`, 프로그램 `cmc.urp` |

> **그리퍼(OnRobot RG2 v2):** 연결, 펜던트 URCap, MuJoCo 사용법은 [docs/RG2.md](docs/RG2.md)에 있습니다. 맥 프로그램은 그리퍼가 달린 것으로 계산합니다. **떼었으면 `--no-gripper`를 붙이세요.** `linux/` 프로그램은 그리퍼를 모르므로 그리퍼를 단 채로 쓰지 마세요.

## 웹 시뮬레이터

**https://perman0519.github.io/ur10_example/**

설치 없이 브라우저만으로 UR10과 RG2를 움직이고 물체를 옮겨 볼 수 있습니다. 실물 로봇에는 연결되지 않습니다. 구조와 제한은 [web_mujoco/README.md](web_mujoco/README.md)에 있습니다. MiR250에 UR7e 두 대를 올린 모바일 양팔 로봇의 자동 공정 시뮬레이션은 [web_mujoco/MOBILE.md](web_mujoco/MOBILE.md)에서 설명합니다. 로컬에서 실행하려면:

```bash
cd web_mujoco && npm ci && npm run dev
```

## MacBook 손동작 제어 · 로컬 시뮬레이션

내장 카메라로 MuJoCo의 UR10과 RG2를 움직입니다. 이 모드는 Jetson, ROS 2, Docker, SSH 터널 없이 실행되며 실물 로봇에 명령을 보내지 않습니다.

```bash
./mac/run_hand_teleop.sh --mock   # 카메라 없이 모의 입력
./mac/run_hand_teleop.sh          # 내장 카메라 사용
```

둘 중 하나를 실행하세요. MuJoCo 창에서 **TRACKING**을 확인하고 **Space**로 시작합니다. 손바닥을 좌우·상하로 움직이면 팔이 따라가고 엄지와 검지를 붙이면 그리퍼가 닫힙니다. 손을 놓치면 멈추며 Space를 눌러야 다시 움직입니다. **Esc**로 종료합니다. 설치와 설정, 키 설명은 [손동작 제어 안내](docs/HAND_TELEOP.md)에 있습니다.

## MacBook 손동작 제어 · Jetson 연동 시험

손으로는 **좌우·상하 이동과 RG2 폭**만 제어합니다. 앞뒤 이동과 손목 회전은 잠겨 있습니다. Jetson 없이도 Mac에서 Docker Desktop을 켜고 두 터미널에서 시험할 수 있습니다.

```bash
./ros/hand/docker_mock.sh                   # 터미널 1에서 모의 UR 드라이버와 감시 프로세스 실행
./mac/run_hand_teleop.sh --jetson-camera-mock  # 터미널 2에서 카메라와 뷰어 실행
```

카메라 없이 시험하려면 두 번째 명령에 `--jetson-mock`을 사용합니다. `JETSON MOCK`과 `READY`를 확인하고 **Space를 누르는 동안만** 움직입니다. 처음에는 G로 폭을 고정할 수 있습니다.

**실물 모드는 장비에서 검증되지 않았습니다.** 아래 일반 제어 스택과 동시에 실행하지 마세요. [Jetson 전용 실행 절차와 안전 점검](docs/HAND_JETSON.md)을 먼저 확인하세요.

## 실행 순서

```bash
# Jetson (ssh cmcjetson)
cd ~/ur10_example
./run_vision.sh                                   # 카메라, 물체 검출, 종류 확인, foxglove_bridge (stop / status 도 가능)
./run_robot.sh                                    # 로봇 드라이버 + 브리지 (stop / status 도 가능)

# 맥
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 cmcjetson # 터널 (이미 열려 있으면 생략)
mac/cpp/build/monitor                             # (선택) 관절값과 물체가 들어오는지 확인 (아무것도 보내지 않음)
mac/cpp/build/mujoco_control --vision
```

- `run_vision.sh`를 처음 켤 때는 팔을 테이블 마커 네 개 앞에서 치우세요. 검출만 다시 켤 때는 보정이 유지되는 `./run_vision.sh objects`를 씁니다.
- 이동·재생 명령은 Jetson이 보낸 최신 시각을 함께 실어 보내고, 왕복 1초보다 늦게 도착하면 Jetson이 거부합니다. 네트워크가 막혔다 풀리면서 로봇이 뒤늦게 움직이는 것을 막기 위해서입니다.
- Jetson은 이동·재생 명령마다 수락 여부와 이유를 돌려줍니다(`/mujoco/state`의 `reply`). 화면에 `accepted: ...` 또는 `REJECTED: 이유`로 나오고, 2초 안에 답이 없으면 `NO ANSWER ... the robot may still move`가 나옵니다.
- 펜던트 프로그램이 멈춰 있으면 첫 Enter가 서비스 `/mujoco/start_program`(std_srvs/Trigger)으로 시작을 요청합니다. `pendant program started -> press Enter again`이 나오면 다시 Enter를 누르세요.
- `mac/cpp/src/robot_link.cpp`와 Jetson의 브리지는 같은 버전이어야 합니다. 한쪽을 바꾸면 Jetson에도 복사해 빌드하고 다시 시작하세요. `./run_robot.sh bridge`는 드라이버와 펜던트 프로그램을 켜 둔 채 브리지만 다시 시작합니다.
- 맥 프로그램은 C++입니다(`mac/cpp`). 처음 한 번, 그리고 코드를 고친 뒤에 빌드합니다.
  ```bash
  brew install cmake boost eigen glfw nlohmann-json   # 처음 한 번
  pip install mujoco                                  # 처음 한 번, MuJoCo 라이브러리를 여기서 가져옴
  cmake -S mac/cpp -B mac/cpp/build && cmake --build mac/cpp/build -j8
  ctest --test-dir mac/cpp/build                      # 테스트
  ```
- Jetson의 로봇 브리지(`ros2_ws/src/ur10_bridge`)와 물체 종류 확인(`ros2_ws/src/ur10_classifier`)도 C++입니다. 처음 한 번, 그리고 코드를 고친 뒤에 Jetson에서 빌드합니다.
  ```bash
  sudo apt install nlohmann-json3-dev                 # 처음 한 번
  cd ~/ur10_example/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
  colcon build --packages-select ur10_bridge ur10_classifier
  ```
- 정지(Space)는 Jetson이 확인할 때까지 다시 보냅니다. 1초 안에 확인되지 않으면 화면에 `STOP NOT CONFIRMED ... USE THE E-STOP`이 나옵니다.
- **이동 중 Wi-Fi가 끊겨도 로봇은 받은 궤적을 끝까지 실행합니다.** 이때는 Space로 멈출 수 없으니 비상정지 버튼을 손 닿는 곳에 두세요.
- 로봇 없이 시험할 때는 Jetson에서 `USE_MOCK=true ./run_robot.sh`로 실행합니다. 모의 모드에서는 실제 펜던트에 접속하지 않습니다.
- Ubuntu PC나 Jetson에서 MuJoCo까지 모두 실행하는 구성(`linux/`, Docker 없음)은 [linux/README.md](linux/README.md)와 [linux/HANDOVER.md](linux/HANDOVER.md)를 보세요.

### Jetson에서 MuJoCo 실행

Jetson에서도 맥과 같은 C++ MuJoCo 화면과 키를 사용합니다. Jetson 빌드는 ROS 2 Jazzy에 직접 연결됩니다. ROS 작업 공간을 먼저 빌드하세요. [Jetson ROS 2 빌드 안내](ros2_ws/README.md)

```bash
sudo apt install build-essential cmake git libboost-dev libeigen3-dev libglfw3-dev nlohmann-json3-dev python3-venv
./run_mujoco.sh build
```

Jetson 데스크톱의 터미널에서 실행하세요.

```bash
./run_mujoco.sh mirror --demo      # 실물 로봇 없이 창 확인
./run_robot.sh                     # Jetson에서 ROS 드라이버와 로봇 브리지 시작
./run_mujoco.sh mirror            # 실물 관절을 읽어 표시
./run_mujoco.sh control           # 맥과 같은 Enter, Space 조작
```

물체 탐지를 쓰려면 `FOXGLOVE=false ./run_vision.sh`로 카메라 스택을 시작한 뒤 `./run_mujoco.sh control --vision`을 실행하세요. `./run_mujoco.sh monitor`로 터미널에서 관절과 탐지 결과를 확인할 수 있습니다.
- 아래 0단계와 2단계의 맥 이더넷·Docker 내용은 **로봇을 맥에 직접 연결하던 예전 구성**입니다. 지금의 `mac/` 프로그램은 그 구성과 통신하지 않습니다.

## 0단계: 랜 연결과 네트워크 설정 (예전 구성: 맥 직결)

1. 맥북의 USB-C 이더넷 어댑터와 컨트롤 박스의 랜 포트를 랜선으로 직접 연결합니다.
2. **맥에서 설정합니다.** 시스템 설정 → 네트워크 → (이더넷 어댑터) → 세부사항 → TCP/IP
   - IPv4 구성: **수동**
   - IP 주소: `192.168.0.20`
   - 서브넷 마스크: `255.255.255.0`
   - 라우터: 비워 둡니다.
   - 인터넷은 Wi-Fi로 계속 쓰면 됩니다. 인터넷이 안 되면 네트워크 → `···` → 서비스 순서 설정에서 Wi-Fi를 위로 올리세요.
3. **티치펜던트에서 설정합니다.** 로봇 설정 → 네트워크
   - **고정 주소**를 선택하고 IP `192.168.0.100`, 서브넷 마스크 `255.255.255.0`을 입력한 뒤 적용합니다.
   - "정보" 화면에서 "네트워크에 연결되지 않았습니다"라는 문구가 사라졌는지 확인합니다.
4. **맥 터미널에서 연결을 확인합니다.**
   ```bash
   ping -c 3 192.168.0.100
   nc -vz 192.168.0.100 30002   # primary interface
   nc -vz 192.168.0.100 30004   # RTDE
   ```
5. macOS 방화벽이 켜져 있다면 Docker의 수신 연결을 허용해야 합니다(시스템 설정 → 네트워크 → 방화벽).

## 1단계: MuJoCo 모델 (완료)

- 모델 파일은 `models/ur10_cb3.xml`이고 공식 `Universal_Robots_ROS2_Description`의 ur10 메시를 적용했습니다(BSD-3, `models/assets/ur10/LICENSE`).
- 모델만 따로 열어 슬라이더로 관절을 움직여 보려면:
  ```bash
  mjpython -m mujoco.viewer --mjcf models/ur10_cb3.xml
  ```
- 메시를 다시 만들어야 할 때: `python3 -I tools/convert_ur_meshes.py models/assets/ur10` (`pip install trimesh pycollada` 필요)

### 프로파일 테이블

미러링(`models/ur10_table_scene.xml`)과 제어(`models/ur10_control_scene.xml`) 장면에서 로봇은 알루미늄 프로파일 테이블 위에 있습니다. 상판이 z = 0이라 로봇 좌표계는 그대로이고, 바닥만 아래로 내려갑니다. `mujoco_control`는 상판, 하단 선반, 기둥 4개를 상자로 보고 **충돌 검사**도 합니다(여유 3 cm). 충돌 상자는 치수를 바꾸면 함께 바뀌고, 뷰어에서는 geom group 3을 켜면 보입니다.

```bash
python tools/make_profile_table.py                              # 기본 750 x 800 x 790 mm
python tools/make_profile_table.py --height 1.0                 # 높이 변경
python tools/make_profile_table.py --glb out/ur10_on_table.glb  # 로봇 + 테이블을 파일 하나로 (trimesh 필요)
```

| 항목 | 값 | 근거 (2026-12-15) |
|---|---|---|
| 상판 | 750 × 800 mm | 두 카메라 영상을 z = 0 평면에 펴서 잰 모서리 752 × 805 mm. 같은 좌표계의 `/objects/detections` 마우스(105.4 × 69.2 mm)로 7.1 × 7.6개 길이 |
| 중심, yaw | (-220, -33) mm, -1.0° | 같은 모서리 네 점. 모델과의 차이 1~6 mm |
| 높이 | 790 mm | D435i 깊이로 잰 바닥 평면 |
| 하단 선반 윗면 | 바닥에서 120 mm | D435i 깊이 |
| 프로파일 | 빔 40 × 40, 기둥 80 × 80, 홈 간격 40 mm | 정면을 편 영상 |
| 슬롯 단면, 상판 두께 20 mm, 하단 선반 빔 배치 | | 가정값 |

## 2단계: Docker로 ROS 2 드라이버 실행 (예전 구성: 맥 직결)

### 펜던트에 External Control URCap 설치 (처음 한 번만)
1. <https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap/releases>에서 `externalcontrol-x.x.x.urcap` 파일을 받아 USB 메모리에 복사합니다.
2. 펜던트에서 로봇 설정 → URCaps → `+` → USB 안의 파일을 선택하고 재시작합니다.
3. 설치(Installation) 탭 → External Control에서 **Host IP `192.168.0.20`**, **Port `32002`**를 입력합니다.
   - 기본값 50002가 아닙니다. UR 기본 포트(50001~50004)는 macOS의 임시 포트 범위와 겹쳐서 Docker가 포트를 열지 못하는 일이 생기기 때문에 이 구성에서는 32001~32004를 씁니다.
4. 새 프로그램을 만들고 구조 → URCaps → **External Control** 노드를 추가한 뒤 이름을 정해 저장합니다(예: `ros.urp`).

### 실행
```bash
docker compose build             # 처음 한 번만 (몇 분 걸립니다)
docker compose up                # driver와 bridge를 함께 실행
```
그다음 펜던트에서 `ros.urp` 프로그램을 **Play**합니다. 드라이버 로그에 `Robot connected to reverse interface. Ready to receive control commands.`가 나오면 연결된 것입니다.

로봇 없이 테스트하려면:
```bash
USE_MOCK=true docker compose up
```

## 3단계: MuJoCo 미러링 (맥)

```bash
mac/cpp/build/mujoco_mirror           # Jetson에서 관절 값을 받아 미러링
mac/cpp/build/mujoco_mirror --demo    # 로봇 없이 동작 확인
```
터미널에 1초마다 수신 속도(Hz), 관절 각도, 플랜지 위치(`flange mm`)와 회전 벡터가 출력됩니다.
펜던트에서 로봇을 수동으로 조그하면 MuJoCo 모델도 똑같이 움직여야 하고 플랜지 값은 펜던트의 이동 탭(TCP 오프셋을 0으로 했을 때) 값과 맞아야 합니다.

## 4단계: MuJoCo에서 로봇 제어 (맥)

```bash
mac/cpp/build/mujoco_control
```
- 화면에 로봇이 두 대 보입니다. **불투명한 로봇은 실제 로봇**이고, **반투명 초록 로봇은 목표 자세**입니다.
- 목표 자세는 두 가지 방법으로 정합니다.
  - **슬라이더:** 오른쪽 패널의 Control에서 pan, lift, elbow, wrist1~3을 조절합니다.
  - **끝단 드래그(IK):** 주황 공을 **더블클릭**(Ctrl 없이)으로 선택하면 공이 밝게 강조됩니다. 그다음 **Ctrl을 누른 채 오른쪽 버튼으로 드래그**하면 이동하고(Shift를 함께 누르면 수평면에서 이동) **Ctrl을 누른 채 왼쪽 버튼으로 드래그**하면 회전합니다. 트랙패드에서 오른쪽 버튼 드래그는 Ctrl을 누른 채 두 손가락으로 누르고 끌면 됩니다. 마우스를 쓰는 편이 훨씬 편합니다.
- 키 조작

  | 키 | 동작 |
  |---|---|
  | **Enter** | 목표 자세를 로봇에 전송합니다. 전송할 때만 로봇이 움직입니다. |
  | **Space** | **정지.** 진행 중인 이동을 취소하고 그 자리에서 멈춥니다. |
  | **`** (1 왼쪽 키) | 목표 자세를 실제 로봇의 현재 자세로 되돌립니다. |

### 데모 움직임 보내기 (`--demo`)
```bash
mac/cpp/build/mujoco_control --demo                    # 기본: ±15°, 30초
mac/cpp/build/mujoco_control --demo --amp 10 --duration 20
```
- `mujoco_mirror --demo`와 같은 사인파 움직임이지만, **현재 자세를 중심으로** 흔듭니다. 처음에 HOME 자세로 크게 이동하지 않습니다.
- 초록 목표 로봇이 같은 움직임을 계속 반복해서 미리 보여줍니다. 주변 물체에 닿지 않는지 확인한 뒤 **Enter**를 누르면 로봇이 한 번 재생합니다. **Space**를 누르면 정지합니다.
- 처음과 마지막 3초는 서서히 커지고 작아지는 구간이라, 로봇은 정지 상태에서 시작해 **시작 자세로 돌아와 멈춥니다.**
- 진폭은 최대 25°, 길이는 8~120초까지 설정할 수 있습니다. 최고 속도는 ±15°일 때 약 7°/s이고, 여기에 펜던트 속도 슬라이더 비율이 곱해집니다.
- 브리지는 궤적의 모든 점을 다시 검사합니다. 관절 범위와 구간별 속도(`MAX_JOINT_VEL`)를 확인하고, 시작점이 현재 자세에서 1° 넘게 떨어져 있거나 끝이 정지 상태가 아니면 거부합니다. 맥에서는 모든 점에 대해 높이(`--zmin`)를 검사합니다.

### 픽앤플레이스 데모 (`--pick`)
```bash
mac/cpp/build/mujoco_control --pick                          # 기본: 2사이클, 약 3.7분
mac/cpp/build/mujoco_control --pick --cycles 3               # 약 5.3분
mac/cpp/build/mujoco_control --pick --at -0.70,-0.16,0.30 --turn -90 --lift 0.15
```
- 그리퍼가 있으면 실제로 열고 닫습니다([docs/RG2.md](docs/RG2.md)). `--no-gripper`이면 "잡기"는 **2초 정지**로 대신합니다. MuJoCo에서는 파란 가상 상자가 집혀서 옮겨지는 모습으로 보입니다. 노란 받침이 A, 초록 받침이 B입니다.
- 순서는 이렇습니다. 도구는 처음부터 끝까지 **바닥을 수직으로** 향합니다.
  1. 현재 자세에서 A 위 `--lift`(기본 15 cm) 지점으로 이동합니다.
  2. A로 **수직 하강**합니다(최고 3 cm/s). 2초 정지해서 잡습니다.
  3. **수직으로 들어 올립니다.** 베이스를 `--turn`(기본 -90°, +y 쪽)만큼 돌립니다. 상자도 같이 돌아갑니다.
  4. B로 수직 하강합니다. 2초 정지해서 놓습니다. 다시 들어 올립니다.
  5. B에서 A로 같은 방법으로 되돌려 놓습니다(1사이클). 사이클이 끝나면 처음 자세로 돌아옵니다.
- `--at`은 A에서의 **물체 중심 = 손가락 사이** 위치입니다(x,y,z, m, 베이스 기준). `--no-gripper`이면 **플랜지 위치**이고, 아래 상자와 플랜지 설명은 이 경우입니다. B는 A를 베이스 축 기준으로 `--turn`만큼 돌린 위치입니다.
  - 가상 상자는 한 변이 8 cm이고 플랜지 바로 아래에 붙습니다. 그래서 z = 0.08이면 상자가 바닥(z = 0, 로봇 설치면)에 놓입니다.
  - 기본값 `-0.70,-0.16,0.30`은 베이스 면에서 30 cm **위 허공**입니다. 실제로 물건을 놓을 위치를 쓰려면 펜던트에서 도구를 아래로 향하게 하고 플랜지를 그 위치로 옮깁니다. 이동 탭의 TCP X/Y/Z(베이스 기준, mm)를 읽어 m로 바꿔 넣으면 됩니다.
  - 테이블이나 물체는 `workspace.xml`에도 넣어야 충돌 검사가 됩니다. 하강 지점이 물체에 3 cm보다 가까우면 충돌로 판정됩니다.
- 수직 이동 최고 속도는 `--zspeed`(기본 0.1 m/s, 최대 0.5)입니다. 기본값으로 3사이클에 약 1분 걸립니다. 길게 보여 주려면 `--zspeed 0.03 --speed 0.3`처럼 낮추세요.
- 관절 속도는 브리지 제한(`MAX_JOINT_VEL`, 115°/s)의 `--speed`(기본 0.7)배로 계획합니다. 여기에 펜던트 속도 슬라이더 비율이 다시 곱해집니다. 슬라이더를 낮추면 데모가 그만큼 느려지고 길어집니다.
- 전체 길이는 350초 이하여야 합니다(브리지 제한 360초). 길면 `--cycles`를 줄이세요.
- 미리보기, Enter 재생, Space 정지는 `--demo`와 같습니다. 왼쪽 아래에 현재 단계(예: `cycle 1/2: lift`)가 표시됩니다.

### 안전장치
- 전송 전에 맥에서 검사합니다. 로봇 데이터가 들어오고 있는지, 펜던트 프로그램이 실행 중인지, 손목이 베이스 기준 높이 `--zmin`(기본 50 mm)보다 위에 있는지 확인합니다.
- 브리지에서도 독립적으로 검사합니다. 관절 범위를 확인하고, **최대 115°/s(`MAX_JOINT_VEL=2.0`, UR10 하드웨어 최대는 베이스·어깨 120°/s), 최소 1초**로 시간을 늘려서 보냅니다. 계획보다 0.5 rad 넘게 뒤처지면 동작을 중단합니다(`PATH_TOLERANCE`). 펜던트 프로그램이 실행 중이 아니면 거부하고, 이동 중에 오는 새 명령도 거부합니다.
- 실제 속도는 위 속도에 **펜던트 속도 슬라이더 비율**을 곱한 값입니다. 처음에는 10~20%로 시작하세요.
- 제한값은 `.env`의 `MAX_JOINT_VEL`, `MIN_DURATION`에서 바꿀 수 있습니다. 바꾼 뒤에는 Jetson에서 `./run_robot.sh`로 다시 시작하세요.
- **충돌 검사:** 공식 충돌 메시로 **자기 충돌**, **프로파일 테이블**, `models/workspace.xml`에 적은 **주변 물체**와의 충돌을 검사합니다. 테이블과 주변 물체에는 3 cm 여유를 둡니다.
  - 슬라이더나 IK 이동은 목표 자세뿐 아니라 **현재 자세에서 목표까지 가는 경로 40곳**을 검사합니다.
  - 데모는 궤적의 **모든 점**을 검사합니다.
  - 문제가 있는 목표는 **로봇이 빨갛게** 표시되고 Enter를 눌러도 전송되지 않습니다.
  - 충돌 메시는 실제 모양을 감싸는 볼록 형태라 실제보다 약간 크게 잡힙니다. 아주 바짝 접힌 자세는 실제로는 괜찮아도 충돌로 판정될 수 있습니다.
  - **테이블과 `workspace.xml` 외의 물체(사람, 새로 놓은 물건, 케이블 등)는 검사하지 않습니다.**

### 주변 물체 등록 (`models/workspace.xml`)
- 초록 벽과 흰 벽이 등록되어 있습니다(미러링 화면에도 보임). 기준은 2026-12-15 측정값입니다.
  - 초록 벽: 로봇 중심에서 +x로 0.495 m(베이스 플랜지 뒤끝에서 40 cm). **옮길 예정인 위치입니다.** 2026-12-15에 D435i로 잰 실제 잎 표면은 0.30 m(뒤끝에서 약 20 cm)이고 잎마다 ±5 cm쯤 들쭉날쭉합니다. 실제로 옮기기 전에는 충돌 검사가 벽에 부딪히는 동작을 통과시키므로 로봇을 움직이지 마세요. 옮기지 않고 쓰려면 `green_wall`의 `pos` x를 0.332로 되돌리세요.
  - 흰 벽: 로봇 중심에서 -y로 0.84 m. C920 영상의 벽과 바닥 경계선으로 계산했습니다. 두 벽은 로봇 축과 2.6° 틀어져 있습니다.
  - 벽 높이 2.5 m는 가정값입니다. 바닥을 테이블 높이 0.79 m에 맞췄으므로 테이블 높이를 바꾸면 `pos`의 z도 고쳐야 합니다.
  - 잎 무늬는 `python tools/make_wall_texture.py`로 만듭니다.
  - `--pick`의 기본 회전은 벽 반대쪽인 -90°입니다.
  - 로봇의 +y 쪽(카메라 기준 왼쪽)에 있는 크리스마스트리는 등록되어 있지 않아 **검사하지 않습니다.** 2026-12-15 깊이 영상에서는 기본 `--pick`(-90°)의 놓는 지점 B(-0.16, 0.70)에 트리가 있었습니다. 실행 전에 치우세요.
- **벽을 피하는 경로:** `--vision`과 `--pick`은 여러 경로를 차례로 검사해 벽에서 6 cm 이상 떨어지는 첫 번째 경로를 씁니다. 없으면 기본 여유 3 cm로 다시 찾고, 그래도 없으면 보내지 않습니다.
  - 바꿔 보는 것: 팔꿈치가 반대로 눕는 자세(베이스가 최대 180° 더 돎), 베이스 회전과 팔 접기의 순서, 물체 위 접근 높이(`--approach`보다 낮게, 최소 2 cm).
  - 로봇 중심에서 약 30 cm 안쪽의 물체는 팔이 스스로 부딪혀 갈 수 없습니다(`no arm pose fits at the object`).
  - 궤적은 점 사이의 움직임도 약 2° 간격으로 검사합니다.
- 로봇 베이스 좌표계(펜던트의 "베이스" 기준)로 상자를 적습니다. 단위는 m입니다. `pos`는 중심 위치, `size`는 **가로·세로·높이의 절반**입니다.
  ```xml
  <geom class="obstacle" name="table" type="box" pos="0 0 -0.375" size="0.6 0.4 0.375"/>
  ```
- 파일을 저장하고 `mujoco_control`를 다시 실행하면 반영됩니다. 주황색 반투명 상자로 표시됩니다.
- 위치를 잴 때 펜던트의 이동 탭이 편합니다. 플랜지를 물체 모서리에 대고 TCP 좌표(베이스 기준)를 읽으면 됩니다.

## 5단계: 비전 (웹캠 C920)
맥에 직접 연결한 USB 카메라는 맥에서 실행합니다. 터미널 앱에 카메라 권한이 필요합니다(시스템 설정 → 개인정보 보호 및 보안 → 카메라).

**Jetson 카메라 보기 (선택, 로봇 드라이버 불필요)**

두 카메라의 UR base 기준 자동 보정은 [ur10_vision 빌드·실행 안내](ros2_ws/README.md)를 참조하세요. 이미 카메라가 켜져 있으면 `auto_calibration.launch.xml`만 실행합니다.

젯슨에 ROS 2 Jazzy와 `foxglove_bridge`, `usb_cam`, `realsense2_camera`가 설치되어 있으면 세 노드를 한 번에 실행할 수 있습니다. 기존 개별 실행은 먼저 종료하세요.

```bash
scp ros/jetson_cameras.launch.xml cmcjetson:~/  # 맥에서 최초 또는 파일 변경 시
ssh cmcjetson
source /opt/ros/jazzy/setup.bash
ros2 launch ~/jetson_cameras.launch.xml
```

Ctrl+C로 함께 종료합니다. C920 기본값은 `/dev/video6`, 1280×720 YUYV이며 15 FPS를 요청해도 이 기기에서는 10 FPS입니다. 15 FPS는 실행 명령 끝에 `pixel_format:=mjpeg2rgb`를 붙입니다. 장치 번호가 바뀌면 `video_device:=/dev/videoN`으로 지정합니다.
RealSense는 RGB와 정렬 깊이 848×480 15 FPS, 자이로와 가속도를 요청합니다. `No HID info provided, IMU is disabled`가 뜨면 영상은 수신돼도 IMU는 사용할 수 없습니다.

맥에서 Foxglove용 SSH 터널을 유지하세요. 이미 연결되어 있으면 새로 열지 않습니다.

```bash
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 cmcjetson
```

Foxglove에서 `ws://localhost:8765`로 연결하고 Image 패널에 `/webcam/image_raw/compressed`나 `/objects/preview/compressed`를 선택합니다.

### 1) 렌즈 보정 (C920을 다른 카메라로 바꿀 때만)
지금 쓰는 값은 `models/camera_c920.yaml`입니다. 다시 재려면 ChArUco 보드(`python tools/make_charuco_sheet.py`)와 `linux/calibrate_camera.py`를 쓰고([linux/README.md](linux/README.md)), 나온 초점거리·중심·왜곡 값을 `.yaml`에 직접 옮깁니다.

### 2) 카메라와 로봇 좌표 (자동)
- `run_vision.sh`가 상판의 마커 4개로 카메라 위치를 자동 보정합니다. 카메라를 옮겼을 때는 네 개가 모두 보이게 팔을 치우기만 하면 됩니다.
- **마커를 다시 붙이거나 로봇을 옮겼을 때**는 마커 위치를 새로 재야 합니다.
  1. `docs/aruco_markers_A4.pdf`의 80 mm 마커 id 0~3을 상판(로봇 설치면)에 사각형 모양으로 붙입니다.
  2. 맥에서 `mac/cpp/build/mujoco_mirror`를 켭니다. 펜던트 조그나 프리드라이브로 플랜지 중심을 마커 중심 바로 위 5~10 mm에 맞추고(그리퍼는 떼고 합니다), 터미널의 `flange mm` x, y를 적습니다.
  3. `ros2_ws/src/ur10_vision/config/table_markers.yaml`의 `fit`에 m 단위로 적고, Jetson에서 `ur10_vision`을 다시 빌드한 뒤 `./run_vision.sh`를 실행합니다.

### 3) 물체 인식 → 로봇이 물체 위로 가서 가리키기
```bash
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 cmcjetson   # 이미 연결되어 있으면 생략
mac/cpp/build/monitor                               # (선택) 들어오는 물체만 확인
mac/cpp/build/mujoco_control --vision
```
- 물체는 Jetson `ur10_vision`의 `/objects/detections`를 foxglove_bridge로 직접 받습니다. 맥에서 YOLO를 실행할 필요가 없습니다. 주소는 `--foxglove`로 바꿉니다.
- **물체 종류:** 두 카메라가 각각 상판 전체에서 YOLO로 물체를 찾습니다. 깊이 측정이 가능하면 그 위치와 높이를 우선합니다. 깊이에서 놓쳐도 한쪽 카메라에서 시야가 가리지 않고 마우스가 확실히 보이면 윤곽으로 위치와 방향을 구합니다. 화면에 `C920 only` 또는 `D435i only`가 뜰 때 높이는 이전 측정값이나 기본값입니다. **기본 목표는 `mouse`뿐**이고 `--target cup`이나 `--target any`로 바꿉니다. 목록의 `?`는 확인 중, `unknown`은 아는 종류가 아니라는 뜻입니다. 화면에는 실측 크기 상자로 표시됩니다(분홍 = 목표, 회색 = 나머지).
  - 모델은 이 테이블에서 직접 학습한 `models/yolo/table-seg.pt`(지금은 `mouse`만)를 쓰고, 없으면 COCO 80종 `yolo11s-seg.pt`를 씁니다. 가중치는 git에 없으니 Jetson에 직접 복사합니다.
  - **새 물체나 새 카메라 위치 학습:** Jetson에서 `python3 training/collect.py`를 켜고 물체를 옮겨 놓기를 40번쯤 반복 → `out/dataset/raw`를 맥으로 복사 → `python training/label.py out/dataset/raw`(자동 윤곽, `sheet_*.png`를 눈으로 확인) → `python training/build.py out/dataset/raw out/dataset/yolo` → `python training/train.py out/dataset/yolo`. 찍는 동안 카메라와 팔은 움직이지 않습니다.
  - D435i가 꺼져 있으면 C920만으로 동작합니다. 이때 높이는 잰 값이 아니라 종류별 기본값이나 마지막 측정값입니다.
  - Jetson 준비(처음 한 번): `python3 -m venv --system-site-packages .venv-fusion` 후 `.venv-fusion/bin/pip install -r ros/classifier_requirements.txt`, [yolo11s-seg.pt](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11s-seg.pt)를 `models/yolo/`에 저장. 없으면 종류 없이 동작하며 `any`로만 이동할 수 있습니다.
  - 모델(`.pt`)을 새로 복사하면 분류기를 다음에 시작할 때 C++용(`.torchscript`)으로 자동 변환합니다. 분류기만 다시 시작: `./run_vision.sh classifier`
- 검출 범위는 마커 네 개가 이루는 사각형과 바깥 20 mm까지, 높이 12~150 mm, 한 변 20~300 mm입니다. 자세한 내용은 [ur10_vision 안내](ros2_ws/README.md)를 보세요.
- 목록의 `1 cam`은 카메라 한 대로만 잰 물체라 위치 오차가 더 큽니다.
- **가려진 물체 기억:** 로봇 팔이 D435i의 시야를 막거나 손목이 물체 위에 낮게(30 cm 미만) 있으면, C920에서도 안 보이는 물체는 마지막으로 본 위치를 유지하고 `hidden`으로 표시합니다(흐린 상자). 로봇을 물체로 잘못 재는 것도 막습니다.
  - 가려진 물체와 **종류가 같은** 물체가 다른 곳에 새로 보이면 옮겨진 것으로 보고 번호와 목표를 이어 갑니다(팔이 아직 원래 자리를 가리고 있어도). 종류를 모를 때만 크기로 판단합니다.
  - 번호는 물체에 고정됩니다. 마우스가 하나면 옮기거나 치웠다가 다시 놓아도 같은 번호입니다.
  - 잘 보이는 자리에서 1.5초 넘게 검출되지 않으면 치워진 것으로 보고 지웁니다.
  - 60초 넘게 가려진 물체는 목록에서 지웁니다(다시 보이면 같은 번호로 돌아옵니다). 물체를 카메라에 안 보이는 곳으로 옮기면 알 수 없으니 주의하세요.
- **동작:** Enter를 누르면 로봇이 손목을 물체 긴 변 방향에 맞춰 돌리면서 물체 윗면 위 `--approach`(15 cm)로 갑니다. 그다음 물체 위 `--hover`(5 cm)까지 수직으로 내려가 그 자리(물체 위 `--hover`)에서 멈춥니다 (`--go-back`이면 0.8초 뒤 다시 올라와 처음 자세로 돌아감). 4초 안팎 걸립니다. 아래에 멈춘 상태에서 다음 물체로 갈 때는 먼저 수직으로 올라간 뒤 이동합니다 (상판 위 다른 물체를 쓸고 지나가지 않게). 수직 속도는 `--zspeed`(기본 0.3 m/s)입니다.
- **갈 물체 고르기:** `mujoco_control`를 띄운 **터미널**에 입력하고 Return을 누릅니다. MuJoCo 창 오른쪽 위에 지금 보이는 물체 목록이 번호와 함께 나오고, 지금 목표에는 `>`가 붙습니다.
  - `cup` → 컵만 목표로 합니다.
  - `2` → #2 물체(종류와 상관없이). 그 물체가 사라지면 다른 물체로 바꾸지 않고 Enter를 거부합니다.
  - `any` → 종류와 상관없이 가장 오래 관측된 물체
- 물체가 1초 넘게 안 보이거나 메시지가 밀려서 늦게 오면 Enter를 거부합니다. 보정이 무효가 되면 Jetson이 물체를 보내지 않습니다. 실행 중에는 그 순간의 물체 위치로 고정됩니다.

## 안전 주의
- `mujoco_control`에서 Enter를 누르면 **실제 로봇이 움직입니다.** 처음에는 펜던트의 속도 슬라이더를 10~20%로 낮추고, 비상정지 버튼에 손이 닿는 곳에서 시작하세요.
- 드라이버가 연결된 상태에서는 다른 ROS 명령으로도 로봇이 움직일 수 있습니다. 확인되지 않은 명령은 보내지 마세요.

## 문제 해결
`NO DATA`나 `FROZEN`이 뜨면 먼저 `./restart_robot.sh`를 실행하세요. Jetson에 SSH로 접속해 로봇 연결과 전원 상태를 확인하고, 드라이버와 브리지를 다시 띄운 뒤 관절 데이터가 들어올 때까지 기다립니다. 그다음 펜던트에서 Play를 누르세요 (`./restart_robot.sh --play`로 실행하면 대신 눌러 줍니다). 이 스크립트는 한 번에 하나만 실행하세요.

| 증상 | 확인할 것 |
|---|---|
| 동작 중에 펜던트 프로그램이 멈춤 (`path tolerance violation` 뒤 `Connection to reverse interface dropped`) | 맥이나 Docker가 잠깐 멈춰 드라이버가 로봇 데이터를 제때 못 받은 것. 펜던트 Loop로는 해결되지 않음. `mujoco_control`에서 Enter를 누르면 프로그램을 원격으로 다시 Play하고, 한 번 더 Enter를 누르면 동작을 보냄.  |
| ping 실패 | 맥 이더넷 IP와 서브넷, 펜던트가 고정 주소인지, 랜선 |
| 펜던트에서 External Control이 "Connection refused" | `docker compose up`이 먼저 실행됐는지, URCap Host IP가 192.168.0.20이고 Port가 32002인지, 맥 방화벽 |
| MuJoCo에 `NO DATA` | 화면의 `NO DATA` 뒤에 나오는 이유, SSH 터널, Jetson의 `./run_robot.sh status` |
| 드라이버 로그에 `speed_slider_mask is currently controlled by another RTDE client` | 펜던트 설치 탭에서 EtherNet/IP·PROFINET 비활성화 후 설치 저장. 드라이버는 몇 번 재시도하다가 종료되므로 그다음 `docker compose down && docker compose up -d`로 다시 시작 |
| 미러링이 멈춤, 화면에 `FROZEN` | 로봇이 재부팅되면(URCap 설치, 전원 재투입 등) 드라이버가 RTDE 재연결을 3번 시도하다 포기하고 마지막 값만 계속 보냄 → `docker compose up -d --force-recreate` (`restart`만 하면 브리지가 옛 네트워크에 붙어 꺼질 수 있음). 브레이크가 잠긴 상태에서도 `FROZEN`으로 표시될 수 있음 |
| 펜던트 External Control 프로그램이 몇 초 만에 저절로 멈춤 (`Connection to reverse interface dropped`) | 로봇은 드라이버 명령을 `ROBOT_RECEIVE_TIMEOUT` 안에 못 받으면 프로그램을 끕니다. 드라이버 기본값 40 ms는 맥 Docker에는 짧아서 `.env`에서 0.2 s로 늘렸습니다(`ros/start_driver.sh`). 그래도 멈추면 0.3으로 올리고 `docker compose up -d` |
| `calibration parameters ... don't match` 오류 로그 | 동작에는 지장 없는 경고. 정밀한 TCP가 필요하면 나중에 `ur_calibration`으로 로봇 고유 캘리브레이션 추출 |
| 미러링 방향이 반대거나 어긋남 | `ur_type`이 `ur10`인지 (ur10e가 아님) |
