# UR10 CB3 ↔ Ubuntu 24.04 PC (ROS 2 Jazzy) ↔ MuJoCo

> **맥에서 MuJoCo로 조작하기 (2026-12-15):** `./run_robot.sh`가 켜져 있으면 관절값과 상태가 `/mujoco/state`로 나가고, 명령은 `/mujoco/command`로 들어옵니다(std_msgs/String, JSON). 맥은 foxglove_bridge(127.0.0.1:8765, SSH 터널)로 접속합니다. 이 Jetson의 로봇 쪽 랜은 `nmcli` 연결 `ur10-robot`(192.168.0.20/24)이고, 펜던트 External Control의 Host IP도 192.168.0.20이어야 합니다. 로컬 UDP(`linux/` 프로그램)도 그대로 동작합니다.

> **Jetson C920 + D435i 위치 측정** — [설치, 실행, 검증 가이드](docs/FUSION.md). 새 경로는 ROS 관찰 전용으로 시작합니다. 아래 기존 UR 제어 절차는 카메라 검증에 필요하지 않습니다.

실제 UR10(CB3)의 관절 값을 ROS 2 드라이버로 받아서 Ubuntu PC의 MuJoCo(공식 메시)에 실시간으로 미러링합니다.
**읽기 전용**이라 로봇에 동작 명령을 보내지 않습니다.

```
[UR10 CB3 192.168.0.100] ──랜선── [Ubuntu PC 이더넷 192.168.0.20]
  External Control URCap             ├─ ROS 2: ur_robot_driver + ur_udp_bridge ⇄ UDP 9870(상태) / 9871(명령)┐
                                     └─ MuJoCo: linux/mujoco_mirror.py          ◀───────────────────┘
```

| 항목 | 값 |
|---|---|
| 로봇 | UR10 CB3, URSoftware 3.15.7 |
| 로봇 IP | 192.168.0.100 / 255.255.255.0 |
| PC 이더넷 IP | 192.168.0.20 / 255.255.255.0 |

IP를 바꾸려면 `.env` 파일을 수정하세요.

---

## 0단계: 랜 연결과 네트워크 설정

1. PC의 이더넷 포트(또는 USB 이더넷 어댑터)와 컨트롤 박스의 랜 포트를 랜선으로 직접 연결합니다.
2. **PC에서 설정합니다.** 인터페이스 이름은 `ip link`로 확인합니다(예: `enp3s0`).
   ```bash
   sudo nmcli con add type ethernet ifname enp3s0 con-name ur10 \
        ipv4.method manual ipv4.addresses 192.168.0.20/24 ipv4.never-default yes ipv6.method disabled
   sudo nmcli con up ur10
   ```
   - 게이트웨이는 넣지 않습니다(`never-default`). 인터넷은 Wi-Fi로 계속 쓰면 됩니다.
   - GUI로 하려면 설정 → 네트워크 → 유선 → IPv4 → **수동**, 주소 `192.168.0.20`, 넷마스크 `255.255.255.0`, 게이트웨이 비움.
3. **티치펜던트에서 설정합니다.** 로봇 설정 → 네트워크
   - **고정 주소**를 선택하고 IP `192.168.0.100`, 서브넷 마스크 `255.255.255.0`을 입력한 뒤 적용합니다.
   - "정보" 화면에서 "네트워크에 연결되지 않았습니다"라는 문구가 사라졌는지 확인합니다.
4. **PC 터미널에서 연결을 확인합니다.**
   ```bash
   ping -c 3 192.168.0.100
   nc -vz 192.168.0.100 30002   # primary interface
   nc -vz 192.168.0.100 30004   # RTDE
   ```
5. ufw가 켜져 있다면(`sudo ufw status`) 로봇이 PC로 들어오는 포트를 허용합니다.
   ```bash
   sudo ufw allow from 192.168.0.100 to any port 32001:32004 proto tcp
   ```

## 1단계: MuJoCo 모델 (완료)

- 모델 파일은 `models/ur10_cb3.xml`이고 공식 `Universal_Robots_ROS2_Description`의 ur10 메시를 적용했습니다(BSD-3, `models/assets/ur10/LICENSE`).
- 모델만 따로 열어 슬라이더로 관절을 움직여 보려면:
  ```bash
  python -m mujoco.viewer --mjcf models/ur10_cb3.xml
  ```
- 메시를 다시 만들어야 할 때: `python3 -I tools/convert_ur_meshes.py models/assets/ur10` (`pip install trimesh pycollada` 필요)

## 2단계: ROS 2 드라이버 실행

### 펜던트에 External Control URCap 설치 (처음 한 번만)
1. <https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap/releases>에서 `externalcontrol-x.x.x.urcap` 파일을 받아 USB 메모리에 복사합니다.
2. 펜던트에서 로봇 설정 → URCaps → `+` → USB 안의 파일을 선택하고 재시작합니다.
3. 설치(Installation) 탭 → External Control에서 **Host IP `192.168.0.20`**, **Port `32002`**를 입력합니다.
   - 기본값 50002가 아닙니다. UR 기본 포트(50001~50004)는 OS의 임시 포트 범위(Linux 32768~60999)와 겹칠 수 있어서 이 구성에서는 32001~32004를 씁니다.
4. 새 프로그램을 만들고 구조 → URCaps → **External Control** 노드를 추가한 뒤 이름을 정해 저장합니다(예: `ros.urp`).

### ROS 2 Jazzy와 UR 드라이버 설치 (처음 한 번만)
```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
ROS_APT=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | cut -d'"' -f4)
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT}/ros2-apt-source_${ROS_APT}.noble_all.deb"
sudo apt install -y /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-jazzy-ur python3-numpy netcat-openbsd
```
- 브리지는 시스템 파이썬(`/usr/bin/python3`)으로 돌아갑니다. MuJoCo·YOLO용 venv와는 따로입니다.

### 실시간 우선순위 (권장, 처음 한 번만)
드라이버는 로봇과 통신하는 스레드를 실시간(FIFO) 우선순위로 돌리려고 합니다. 권한이 없으면 경고만 내고 일반 우선순위로 돕니다.
```bash
sudo groupadd -f realtime
sudo usermod -aG realtime $USER
printf '@realtime soft rtprio 99\n@realtime hard rtprio 99\n@realtime soft memlock unlimited\n@realtime hard memlock unlimited\n' \
  | sudo tee /etc/security/limits.d/99-realtime.conf
```
다시 로그인한 뒤 `ulimit -r`이 99로 나오면 됩니다.

### 실행
```bash
./run_robot.sh                   # driver와 bridge를 백그라운드로 실행 (이미 떠 있으면 새로 띄움)
./run_robot.sh status            # 실행 여부와 브리지의 마지막 로그
./run_robot.sh stop              # 둘 다 종료
./run_robot.sh fg                # 이 터미널에서 실행, Ctrl+C로 둘 다 종료
```
- 로그는 `logs/driver.log`, `logs/bridge.log`에 쌓입니다(`tail -f logs/*.log`).
- `.env` 값을 읽어 씁니다. 환경변수로 주면 그 값이 우선합니다.
- ROS 통신은 이 PC 안으로만 한정합니다(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). 브리지의 명령 포트(UDP 9871)도 `127.0.0.1`에서만 받습니다.

그다음 펜던트에서 `ros.urp` 프로그램을 **Play**합니다. `logs/driver.log`에 `Robot connected to reverse interface. Ready to receive control commands.`가 나오면 연결된 것입니다.

로봇 없이 테스트하려면:
```bash
USE_MOCK=true ./run_robot.sh fg
```

## 3단계: MuJoCo 미러링 (호스트)

```bash
python linux/mujoco_mirror.py           # 브리지에서 관절 값을 받아 미러링
python linux/mujoco_mirror.py --demo    # 로봇도 드라이버도 없이 동작 확인
```
터미널에 1초마다 수신 속도(Hz), 관절 각도, TCP 위치(mm)와 회전 벡터가 출력됩니다.
펜던트에서 로봇을 수동으로 조그하면 MuJoCo 모델도 똑같이 움직여야 하고 TCP 값은 펜던트의 이동 탭(툴 = 플랜지, TCP 오프셋 0 기준) 값과 맞아야 합니다.

## 4단계: MuJoCo에서 로봇 제어 (호스트)

```bash
python linux/mujoco_control.py     # mujoco_mirror.py와 같은 포트를 쓰므로 동시에 실행하지 마세요
```
- 화면에 로봇이 두 대 보입니다. **불투명한 로봇은 실제 로봇**이고 **반투명 초록 로봇은 목표 자세**입니다.
- 목표 자세는 두 가지 방법으로 정합니다.
  - **슬라이더:** 오른쪽 패널의 Control에서 pan, lift, elbow, wrist1~3을 조절합니다.
  - **끝단 드래그(IK):** 주황 공을 **더블클릭**(Ctrl 없이)으로 선택하면 공이 밝게 강조됩니다. 그다음 **Ctrl을 누른 채 오른쪽 버튼으로 드래그**하면 이동하고(Shift를 함께 누르면 수평면에서 이동) **Ctrl을 누른 채 왼쪽 버튼으로 드래그**하면 회전합니다. 마우스를 쓰는 편이 훨씬 편합니다.
- 키 조작

  | 키 | 동작 |
  |---|---|
  | **Enter** | 목표 자세를 로봇에 전송합니다. 전송할 때만 로봇이 움직입니다. |
  | **Space** | **정지.** 진행 중인 이동을 취소하고 그 자리에서 멈춥니다. |
  | **`** (1 왼쪽 키) | 목표 자세를 실제 로봇의 현재 자세로 되돌립니다. |

### 데모 움직임 보내기 (`--demo`)
```bash
python linux/mujoco_control.py --demo                    # 기본: ±15°, 30초
python linux/mujoco_control.py --demo --amp 10 --duration 20
```
- `mujoco_mirror.py --demo`와 같은 사인파 움직임이지만 **현재 자세를 중심으로** 흔듭니다. 처음에 HOME 자세로 크게 이동하지 않습니다.
- 초록 목표 로봇이 같은 움직임을 계속 반복해서 미리 보여줍니다. 주변 물체에 닿지 않는지 확인한 뒤 **Enter**를 누르면 로봇이 한 번 재생합니다. **Space**를 누르면 정지합니다.
- 처음과 마지막 3초는 서서히 커지고 작아지는 구간이라 로봇은 정지 상태에서 시작해 **시작 자세로 돌아와 멈춥니다.**
- 진폭은 최대 25°, 길이는 8~120초까지 설정할 수 있습니다. 최고 속도는 ±15°일 때 약 7°/s이고 여기에 펜던트 속도 슬라이더 비율이 곱해집니다.
- 브리지는 궤적의 모든 점을 다시 검사합니다. 관절 범위와 구간별 속도(`MAX_JOINT_VEL`)를 확인하고 시작점이 현재 자세에서 1° 넘게 떨어져 있거나 끝이 정지 상태가 아니면 거부합니다. 호스트에서는 모든 점에 대해 높이(`--zmin`)를 검사합니다.

### 픽앤플레이스 데모 (`--pick`)
```bash
python linux/mujoco_control.py --pick                          # 기본: 2사이클, 약 3.7분
python linux/mujoco_control.py --pick --cycles 3               # 약 5.3분
python linux/mujoco_control.py --pick --at -0.70,-0.16,0.30 --turn 90 --lift 0.15
```
- 그리퍼가 없어서 "잡기"는 **2초 정지**로 대신합니다. MuJoCo에서는 파란 가상 상자가 집혀서 옮겨지는 모습으로 보입니다. 노란 받침이 A, 초록 받침이 B입니다.
- 순서는 이렇습니다. 도구는 처음부터 끝까지 **바닥을 수직으로** 향합니다.
  1. 현재 자세에서 A 위 `--lift`(기본 15 cm) 지점으로 이동합니다.
  2. A로 **수직 하강**합니다(최고 3 cm/s). 2초 정지해서 잡습니다.
  3. **수직으로 들어 올립니다.** 베이스를 `--turn`(기본 90°)만큼 돌립니다. 상자도 같이 90° 돌아갑니다.
  4. B로 수직 하강합니다. 2초 정지해서 놓습니다. 다시 들어 올립니다.
  5. B에서 A로 같은 방법으로 되돌려 놓습니다(1사이클). 사이클이 끝나면 처음 자세로 돌아옵니다.
- `--at`은 A에서의 **플랜지 위치**(x,y,z, m, 베이스 기준)입니다. B는 A를 베이스 축 기준으로 `--turn`만큼 돌린 위치입니다.
  - 가상 상자는 한 변이 8 cm이고 플랜지 바로 아래에 붙습니다. 그래서 z = 0.08이면 상자가 바닥(z = 0, 로봇 설치면)에 놓입니다.
  - 기본값 `-0.70,-0.16,0.30`은 베이스 면에서 30 cm **위 허공**입니다. 실제로 물건을 놓을 위치를 쓰려면 펜던트에서 도구를 아래로 향하게 하고 플랜지를 그 위치로 옮깁니다. 이동 탭의 TCP X/Y/Z(베이스 기준, mm)를 읽어 m로 바꿔 넣으면 됩니다.
  - 테이블이나 물체는 `workspace.xml`에도 넣어야 충돌 검사가 됩니다. 하강 지점이 물체에 3 cm보다 가까우면 충돌로 판정됩니다.
- 수직 이동 최고 속도는 `--zspeed`(기본 0.1 m/s, 최대 0.5)입니다. 기본값으로 3사이클에 약 1분 걸립니다. 길게 보여 주려면 `--zspeed 0.03 --speed 0.3`처럼 낮추세요.
- 관절 속도는 브리지 제한(`MAX_JOINT_VEL`, 115°/s)의 `--speed`(기본 0.7)배로 계획합니다. 여기에 펜던트 속도 슬라이더 비율이 다시 곱해집니다. 슬라이더를 낮추면 데모가 그만큼 느려지고 길어집니다.
- 전체 길이는 350초 이하여야 합니다(브리지 제한 360초). 길면 `--cycles`를 줄이세요.
- 미리보기, Enter 재생, Space 정지는 `--demo`와 같습니다. 왼쪽 아래에 현재 단계(예: `cycle 1/2: lift`)가 표시됩니다.

### 안전장치
- 전송 전에 호스트에서 검사합니다. 로봇 데이터가 들어오고 있는지, 펜던트 프로그램이 실행 중인지, 손목과 플랜지가 베이스 기준 높이 `--zmin`(기본 50 mm)보다 위에 있는지 확인합니다.
- 브리지에서도 독립적으로 검사합니다. 관절 범위를 확인하고 **최대 115°/s(`MAX_JOINT_VEL=2.0`, UR10 하드웨어 최대는 베이스·어깨 120°/s), 최소 1초**로 시간을 늘려서 보냅니다. 계획보다 0.5 rad 넘게 뒤처지면 동작을 중단합니다(`PATH_TOLERANCE`). 펜던트 프로그램이 실행 중이 아니면 거부하고, 이동 중에 오는 새 명령도 거부합니다.
- 실제 속도는 위 속도에 **펜던트 속도 슬라이더 비율**을 곱한 값입니다. 처음에는 10~20%로 시작하세요.
- 제한값은 `.env`의 `MAX_JOINT_VEL`, `MIN_DURATION`에서 바꿀 수 있습니다. 바꾼 뒤에는 `./run_robot.sh`로 다시 시작하세요.
- **충돌 검사:** 공식 충돌 메시로 **자기 충돌**과 `models/workspace.xml`에 적은 **주변 물체**와의 충돌을 검사합니다. 주변 물체와는 3 cm 여유를 둡니다.
  - 슬라이더나 IK 이동은 목표 자세뿐 아니라 **현재 자세에서 목표까지 가는 경로 40곳**을 검사합니다.
  - 데모는 궤적의 **모든 점**을 검사합니다.
  - 문제가 있는 목표는 **로봇이 빨갛게** 표시되고 Enter를 눌러도 전송되지 않습니다.
  - 충돌 메시는 실제 모양을 감싸는 볼록 형태라 실제보다 약간 크게 잡힙니다. 아주 바짝 접힌 자세는 실제로는 괜찮아도 충돌로 판정될 수 있습니다.
  - **`workspace.xml`에 없는 물체(사람, 새로 놓은 물건, 케이블 등)는 검사하지 않습니다.**

### 주변 물체 등록 (`models/workspace.xml`)
- 로봇 베이스 좌표계(펜던트의 "베이스" 기준)로 상자를 적습니다. 단위는 m입니다. `pos`는 중심 위치, `size`는 **가로·세로·높이의 절반**입니다.
  ```xml
  <geom class="obstacle" name="table" type="box" pos="0 0 -0.375" size="0.6 0.4 0.375"/>
  ```
- 파일을 저장하고 `mujoco_control.py`를 다시 실행하면 반영됩니다. 주황색 반투명 상자로 표시됩니다.
- 위치를 잴 때 펜던트의 이동 탭이 편합니다. 플랜지를 물체 모서리에 대고 TCP 좌표(베이스 기준)를 읽으면 됩니다.

## 5단계: 비전 (웹캠 C920)
호스트에서 직접 실행합니다(V4L2). 사용자가 `video` 그룹에 있어야 `/dev/video*`를 열 수 있습니다(`groups`로 확인, 없으면 `sudo usermod -aG video $USER` 후 다시 로그인). 카메라 번호는 `v4l2-ctl --list-devices`(`v4l-utils` 패키지)로 확인합니다.
설치: `pip install opencv-contrib-python ultralytics`. YOLO 모델(`models/yolo/yolo11s-seg.pt`)은 처음 실행할 때 자동으로 받습니다.

### 1) 렌즈 보정 (처음 한 번)
1. `python tools/make_charuco_sheet.py`로 만든 `docs/charuco_A4.pdf`를 **100% 크기로 인쇄**하고 평평한 판에 붙입니다.
2. `python linux/calibrate_camera.py`를 실행합니다.
   - 카메라나 보드를 움직이며 멈춘 상태에서 **Space**로 25~30장 찍습니다. 파란 점이 화면 전체에 퍼지게 찍으세요.
   - **c**를 누르면 `models/camera_c920.json`에 저장됩니다.
3. rms가 0.5 px 이하면 좋습니다. 해상도가 달라도 자동으로 맞춰 씁니다(720p는 1080p를 축소한 같은 화면).

### 2) 카메라와 로봇 좌표 맞추기 (카메라를 옮길 때마다)
1. `docs/aruco_markers_A4.pdf`의 80 mm 마커 id 0~3을 상판(로봇 설치면)에 사각형 모양으로 붙입니다. 카메라에 가리지 않게 붙이세요.
2. 카메라를 고정한 뒤 `python linux/calibrate_extrinsic.py`를 실행합니다. `mujoco_control.py`는 꺼 두세요(같은 UDP 포트).
3. 마커마다 플랜지 중심을 마커 중심 바로 위 5~10 mm에 맞추고 그 마커 번호 키(0~3)를 누릅니다. 펜던트 조그나 프리드라이브로 옮기면 됩니다.
4. 팔을 빼고 **c**를 누르면 `models/camera_extrinsic.json`에 저장됩니다. 오차는 5 mm 안팎이면 정상입니다.

### 3) 물체 인식 → 로봇이 물체 위로 가서 가리키기
```bash
python tools/fetch_object_assets.py              # 처음 한 번: 물체 3D 모델 다운로드 (약 80 MB)
python linux/vision_yolo.py                        # 터미널 1: 아래 27종 인식 (--classes "cup,bottle"로 좁히기, all = COCO 80종)
python linux/mujoco_control.py --vision          # 터미널 2: 인식된 물체가 3D 모델로 상판 위에 보임
```
- **인식 대상 (기본 27종, `--classes`에 이 이름 그대로):**
  - 사무용품: `cell phone`, `mouse`, `remote`, `keyboard`, `book`, `scissors`, `clock`, `laptop`
  - 컵·식기: `cup`, `bottle`, `wine glass`, `bowl`, `fork`, `knife`, `spoon`, `vase`
  - 과일·음식: `apple`, `orange`, `banana`, `carrot`, `broccoli`, `donut`, `sandwich`, `cake`
  - 기타: `sports ball`, `teddy bear`, `toothbrush`
- **MuJoCo 표시:** 1초 안에 본 물체는 종류별로 3D 모델이 인식된 위치와 방향에 놓입니다 (종류마다 신뢰도가 가장 높은 하나). 로봇이 갈 물체 아래에는 분홍 판이 깔립니다.
- **3D 모델 출처 (`models/assets/objects/<종류>/SOURCE.txt`, git에는 안 올라감):**
  - [YCB object set](https://www.ycbbenchmarks.com) 스캔, CC BY 4.0: cup, bowl, bottle, scissors, fork, spoon, knife, apple, orange, banana, sports ball
  - [Google Scanned Objects](https://github.com/kevinzakka/mujoco_scanned_objects) 스캔, CC BY 4.0: mouse, keyboard, book, clock, laptop, teddy bear, sandwich, vase
  - 맞는 스캔이 없어 MuJoCo 기본 도형으로 만든 것: cell phone, remote, wine glass, carrot, broccoli, donut, cake, toothbrush
  - 모델 크기는 실제 물체와 다를 수 있습니다. 표시용일 뿐 충돌 검사에는 쓰지 않습니다.
- **위치 계산:** YOLO 분할 마스크의 윤곽을 물체 윗면 높이의 평면(z = 종류별 기본 높이, 예: 폰 10 mm, 컵 100 mm, 병 200 mm. `--height`로 모두 덮어쓰기)으로 옮긴 뒤, 그 점들을 감싸는 가장 작은 사각형으로 중심 x, y와 방향을 구합니다.
- **한계:** 웹캠은 깊이를 모릅니다. 그래서 물체가 상판 위에 놓여 있고 높이를 안다고 가정합니다. 비스듬히 보면 옆면까지 같이 잡혀서 크기는 실제보다 크게 나옵니다.
- **동작:** Enter를 누르면 로봇이 손목을 물체 긴 변 방향에 맞춰 돌리면서 물체 윗면 위 `--approach`(15 cm)로 갑니다. 그다음 물체 위 `--hover`(5 cm)까지 수직으로 내려가 그 자리(물체 위 `--hover`)에서 멈춥니다 (`--go-back`이면 0.8초 뒤 다시 올라와 처음 자세로 돌아감). 4초 안팎 걸립니다. 아래에 멈춘 상태에서 다음 물체로 갈 때는 먼저 수직으로 올라간 뒤 이동합니다 (상판 위 다른 물체를 쓸고 지나가지 않게). 수직 속도는 `--zspeed`(기본 0.3 m/s)입니다.
- **갈 물체 고르기:** `mujoco_control.py`를 띄운 **터미널**에 입력하고 Return을 누릅니다. MuJoCo 창 오른쪽 위에 지금 보이는 물체 목록이 번호와 함께 나오고 지금 목표에는 `>`가 붙습니다.
  - `2` → 목록의 2번 물체 (같은 종류가 여러 개일 때 특정 하나 고르기)
  - `cup` → 컵 중 신뢰도가 가장 높은 것 (처음부터 정하려면 `--vision --target cup`)
  - `any` 또는 그냥 Return → 종류 상관없이 신뢰도가 가장 높은 것 (기본값)
- 물체가 1초 넘게 안 보이면 Enter를 거부합니다. 실행 중에는 그 순간의 물체 위치로 고정됩니다.

## 6단계: Gazebo 시뮬레이션 — 목표 자세로 이동

실제 로봇 없이 Gazebo 안의 UR10을 원하는 tool0 자세로 보냅니다. 실제 로봇용 driver/bridge와는 ROS 도메인(`ROS_DOMAIN_ID=42`)이 달라서 같이 떠 있어도 서로 섞이지 않습니다. 화면은 가상 디스플레이(Xvfb)에 띄우고 녹화합니다.

```bash
sudo apt install -y ros-jazzy-ur-simulation-gz xvfb ffmpeg   # 처음 한 번
ros/gz_scenario.sh                 # 10회 시나리오 + 녹화
SEED=3 ros/gz_scenario.sh          # 다른 목표 10개
```

- 목표는 시드 고정 난수로 뽑습니다. 손이 닿고 이동 경로가 바닥·베이스와 부딪히지 않는 자세만 씁니다.
- IK는 `ros/gz_goto_pose.py`의 UR10 DH 모델로 풀고 `scaled_joint_trajectory_controller`에 궤적을 보냅니다.
- 오차는 IK/FK가 아니라 Gazebo가 직접 내는 링크 자세(`/world/empty/pose/info`의 `wrist_3_link`, tool0과 같은 위치)로 잽니다.
- 노란 공과 RGB 축이 목표 자세입니다. 충돌 없는 표시용입니다.
- 한 번이라도 1 cm를 넘으면 종료 코드가 0이 아닙니다.

결과는 `out/`에 생깁니다(git에는 안 올라감).

| 파일 | 내용 |
|---|---|
| `gz_scenario.mp4` | Gazebo 화면 녹화, 시도별 목표·오차·PASS 자막 |
| `gz_scenario.json` | 시도별 목표, 관절 명령, 측정 위치, 위치 오차(m), 자세 오차(deg) |
| `gz_scenario.srt` | 자막 원본 |
| `gz_sim.log` | Gazebo/ros2_control 로그 |

한 자세만 보내려면 목표를 인자로 줍니다(base_link 기준, `--xyz`는 m, `--rpy`는 도). 녹화는 `out/gz_scenario.mp4`에 자막 없이 남습니다.

```bash
ros/gz_scenario.sh --xyz 0.6,0.2,0.4 --rpy 180,0,0
```

## 안전 주의
- 지금 구성은 읽기 전용이지만 드라이버가 연결된 상태에서는 ROS에서 로봇을 움직일 수 있습니다. 확인되지 않은 명령은 보내지 마세요.
- 나중에 명령을 보낼 때는 펜던트의 속도 슬라이더를 10~20%로 낮추고 비상정지 버튼에 손이 닿는 곳에서 시작하세요.

## 문제 해결
`NO DATA`나 `FROZEN`이 뜨면 먼저 `./restart_robot.sh`를 실행하세요. 로봇 연결과 전원 상태를 확인하고 드라이버와 브리지를 새로 띄운 뒤(`./run_robot.sh`) 관절 데이터가 들어올 때까지 기다립니다. 그다음 펜던트에서 Play를 누르세요 (`./restart_robot.sh --play`로 실행하면 대신 눌러 줍니다). 이 스크립트는 한 번에 하나만 실행하세요.

| 증상 | 확인할 것 |
|---|---|
| 동작 중에 펜던트 프로그램이 멈춤 (`path tolerance violation` 뒤 `Connection to reverse interface dropped`) | PC가 잠깐 멈춰 드라이버가 로봇 데이터를 제때 못 받은 것. 펜던트 Loop로는 해결되지 않음. `mujoco_control.py`에서 Enter를 누르면 프로그램을 원격으로 다시 Play하고 한 번 더 Enter를 누르면 동작을 보냄. 자주 생기면 YOLO를 `--imgsz 960`으로 돌려 PC 부하를 줄이기 |
| ping 실패 | PC 이더넷 IP와 서브넷(`ip addr`), 펜던트가 고정 주소인지, 랜선 |
| 펜던트에서 External Control이 "Connection refused" | `./run_robot.sh`가 먼저 실행됐는지, ufw(0단계 5), URCap Host IP가 192.168.0.20이고 Port가 32002인지 |
| MuJoCo에 `NO DATA` | `logs/bridge.log`에서 joint_states Hz가 0이 아닌지, `.env`의 UDP_PORT |
| 드라이버 로그에 `speed_slider_mask is currently controlled by another RTDE client` | 펜던트 설치 탭에서 EtherNet/IP·PROFINET 비활성화 후 설치 저장. 드라이버는 몇 번 재시도하다가 종료되므로 그다음 `./run_robot.sh`로 다시 시작 |
| 미러링이 멈춤, 화면에 `FROZEN` | 로봇이 재부팅되면(URCap 설치, 전원 재투입 등) 드라이버가 RTDE 재연결을 3번 시도하다 포기하고 마지막 값만 계속 보냄 → `./restart_robot.sh`. 브레이크가 잠긴 상태에서도 `FROZEN`으로 표시될 수 있음 |
| 펜던트 External Control 프로그램이 몇 초 만에 저절로 멈춤 (`Connection to reverse interface dropped`) | 로봇은 드라이버 명령을 `ROBOT_RECEIVE_TIMEOUT` 안에 못 받으면 프로그램을 끕니다. 드라이버 기본값 40 ms는 macOS의 Docker에서 짧아서 `.env`에서 0.2 s로 늘렸습니다(`ros/start_driver.sh`). 그래도 멈추면 0.3으로 올리고 `./run_robot.sh` |
| `calibration parameters ... don't match` 오류 로그 | 동작에는 지장 없는 경고. 정밀한 TCP가 필요하면 나중에 `ur_calibration`으로 로봇 고유 캘리브레이션 추출 |
| 미러링 방향이 반대거나 어긋남 | `ur_type`이 `ur10`인지 (ur10e가 아님) |
