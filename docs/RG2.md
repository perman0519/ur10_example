# OnRobot RG2 v2 그리퍼

펜던트(OnRobot URCap)와 MuJoCo 양쪽에서 같은 그리퍼를 씁니다. 2026-12-17 기준 모의 로봇과 가짜 Compute Box로만 시험했고, **실물에서는 아직 확인하지 않았습니다.**

```
                    ┌── UR10 컨트롤 박스 192.168.0.100  ── OnRobot URCap ──┐
스위칭 허브 ────────┼── Jetson           192.168.0.20   ── Modbus TCP ────┤
                    └── Compute Box      192.168.0.30 <────────────────────┘
                              │ 그리퍼 케이블
                        Quick Changer + RG2 v2
맥 MuJoCo ── SSH 터널 ── Jetson ur10_bridge
```

- External Control이 실행 중이면 펜던트의 OnRobot 툴바는 꺼집니다. 이때는 MuJoCo로 움직입니다. 프로그램을 멈추면 툴바를 쓸 수 있습니다.
- MuJoCo 쪽은 URCap을 거치지 않고 Jetson이 Compute Box에 직접 명령합니다. URCap 설치가 안 되어도 동작합니다.

## 1. 대여품 확인

| 필요한 것 | 메모 |
|---|---|
| RG2 v2 본체, 표준 고무 핑거팁 | 핑거팁은 손가락 **안쪽**에 끼운 상태를 기준으로 모델을 만들었습니다 |
| Quick Changer (로봇 쪽), M6×8 나사 4개, Ø6×10 핀 | 조임 토크 10 Nm |
| **Compute Box**, 24 V 전원, 그리퍼 케이블, 랜선 | 없으면 MuJoCo에서 실물 그리퍼를 움직일 수 없습니다 |
| 스위칭 허브, 랜선 3개 | 컨트롤 박스 랜 포트가 하나라서 필요합니다 |
| OnRobot USB (URCap 파일) | 없으면 onrobot.com/downloads |

> **일반 Quick Changer를 CB3 손목의 툴 커넥터에 꽂지 마세요.** 제조사가 금지합니다. 툴 커넥터에는 "Quick Changer for I/O"만 연결할 수 있고, 그 방식은 펜던트 전용입니다.

## 2. 장착과 배선

1. 로봇 전원을 끄고 Quick Changer를 플랜지에 핀을 맞춰 조립합니다. RG2를 걸고 딸깍 소리가 날 때까지 젖힙니다.
2. RG2의 기울기 브래킷은 0°(똑바로)로 둡니다.
3. 케이블을 Compute Box에 연결하고, 손목을 돌려도 당겨지지 않게 여유를 두어 고정합니다.
4. 허브에 로봇, Jetson, Compute Box를 연결합니다.

## 3. Compute Box 주소: 192.168.0.30

1. DIP 3을 OFF, DIP 4를 ON으로 바꾸고 전원을 껐다 켭니다(고정 주소 해제, DHCP 서버 끔).
2. 이 상태에서는 공유기에서 주소를 받습니다. Compute Box를 잠깐 공유기에 연결하고 OnRobot Discovery Tool로 주소를 찾습니다.
3. 브라우저로 접속합니다. 처음 로그인은 `admin` / `OnRobot`이고 새 비밀번호를 정하게 됩니다.
4. Configuration → Network mode **Static IP**, `192.168.0.30`, `255.255.255.0`으로 저장합니다.
5. Devices → RG2에서 **Fingertip offset 4.6 mm**(표준 핑거팁 안쪽)를 저장하고, 폭 슬라이더로 움직여 봅니다.
6. 허브로 옮겨 연결하고 Jetson에서 `ping 192.168.0.30`을 확인합니다.

주소를 바꾸기 어려우면 공장 설정(DIP 3 ON, 192.168.1.1) 그대로 MuJoCo 쪽만 쓸 수 있습니다. Jetson 랜에 `192.168.1.2/24`를 추가하고 `.env`의 `GRIPPER_IP`를 `192.168.1.1`로 바꾸면 됩니다. 이때 로봇은 다른 대역이라 URCap은 Compute Box를 찾지 못합니다.

## 4. 펜던트 (URCap)

조건: PolyScope 3.11 이상(지금 3.15.7), **컨트롤러 CB3.1**. 구형 CB3라면 지원 대상이 아닙니다.

1. 로봇 설정 → URCaps → `+` → USB의 `UR/URCAP` 폴더에서 OnRobot 파일을 열고 재시작합니다. 예전 OnRobot URCap이 있으면 먼저 지웁니다. External Control은 그대로 둡니다.
2. 설치 탭 → OnRobot Setup → Device info에서 Compute Box의 RG2를 고릅니다. Mounting은 0°, Fingertip offset은 4.6 mm입니다.
3. 설치 탭에서 무게를 확인합니다. RG2 0.78 kg + Quick Changer 0.06 kg이고, 무게중심은 플랜지에서 약 73 mm입니다. 무게가 틀리면 프리드라이브 때 팔이 흐르거나 보호 정지가 걸립니다.
4. 설치를 저장하고, 왼쪽 위 OnRobot 아이콘의 툴바로 열기와 닫기를 해 봅니다.

펜던트 프로그램에서는 RG Grip 노드나 스크립트 `rg_grip(폭mm, 힘N)`을 씁니다.

URCap을 설치한 뒤 드라이버가 RTDE 레지스터 충돌로 종료되면 OnRobot Setup → RTDE Registers의 Offset을 바꿉니다.

## 5. Jetson

```bash
cd ~/ur10_example                 # 코드를 먼저 동기화 (ros2_ws/src/ur10_bridge, .env)
cd ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon build --packages-select ur10_bridge
cd .. && ./run_robot.sh bridge
tail -f logs/bridge.log           # gripper ... 경고가 없으면 연결된 것
```

`.env`의 `GRIPPER_IP`가 Compute Box 주소입니다. 비우면 그리퍼 없이 동작합니다.

## 6. 맥 (MuJoCo)

```bash
cmake -S mac/cpp -B mac/cpp/build && cmake --build mac/cpp/build -j
mac/cpp/build/mujoco_control                                              # 수동
mac/cpp/build/mujoco_control --pick --at -0.50,-0.16,0.03 --object 0.04   # 실제로 집어 옮기기
mac/cpp/build/mujoco_control --no-gripper                                 # 그리퍼를 뗐을 때
```

- **수동:** 오른쪽 Control의 `grip mm` 슬라이더로 폭을 정하고 Enter를 누릅니다. 팔 목표도 바꿨다면 첫 Enter는 팔, 팔이 도착한 뒤의 Enter가 그리퍼입니다. Space는 둘 다 멈춥니다.
- **`--pick`:** A 위에서 열기 → 하강 → 닫기 → B로 이동 → 열기를 Jetson이 순서대로 실행합니다. 그리퍼 동작이 끝나야 팔이 다음으로 움직입니다.
  - `--at`은 **물체 중심**의 위치(로봇 베이스 기준, m)입니다.
  - `--object`는 손가락 사이에 들어갈 물체 폭입니다(5~80 mm). 손가락이 벌어지는 방향은 초록 로봇 미리보기로 확인합니다.
  - `--force`는 잡는 힘입니다(3~40 N, 기본 20).
  - 손가락 사이에 아무것도 없으면 멈추고 `nothing between the fingers`가 나옵니다. 옮기다 놓치면 멈추고 `the object slipped out of the gripper`가 나옵니다.
- **`--vision`:** 지금까지처럼 물체 위를 가리키기만 합니다. `--hover`는 이제 플랜지가 아니라 **손가락 끝**에서 물체까지의 거리입니다.
- **`--into-box`:** 마우스를 집어 **세워서** 이름이 `box`인 물체에 넣습니다. Enter를 한 번 누르면 끝까지 이어집니다. Space로 멈춥니다.
  1. 손목 카메라가 마우스 바로 위로 가서 위치를 다시 잽니다. 8초 안에 재지 못하면 멈추고 알립니다.
  2. 이어서 감싸기 → 들기 → 손목을 90° 눕혀 상자 위로 → 테두리 위 3 mm까지 내리기 → 놓기 → 올라오기.
  - 그리퍼가 연결되지 않았으면 잡기와 놓기는 1.2초 정지로 대신합니다. 손가락 폭은 `--opening`(고무 패드 사이, 기본 0.075 m)으로 봅니다.
  - 마우스 정중앙을 손끝이 상판 위 5 mm인 높이에서 35 N으로 잡습니다. 놓을 때 마우스는 상자 안으로 약 32 mm 들어가 있고 나머지는 떨어집니다. 2026-12-18에 20 mm 뒤쪽을 14 mm 높이에서 20 N으로 잡았을 때는 3번 중 2번 미끄러졌습니다.
  - 두 고정 카메라가 본 상자 위치가 8 mm 넘게 다르거나 한 대만 상자를 보면 움직이지 않습니다.
  - 다른 물체는 잰 크기의 상자로 보고 피합니다. 손목 회전은 카메라 케이블 때문에 ±200°로 제한합니다.
  - 기본 속도는 관절 최대의 30%, 수직 이동 8 cm/s입니다.
- 벌어지는 폭은 최대 100 mm입니다(표준 핑거팁 기준, 알루미늄 손가락 사이는 110 mm).
- 들고 있는 물체는 충돌 검사에 들어가지 않습니다.

## 7. 실물에서 처음 켤 때

1. **팔을 움직이기 전에** `mac/cpp/build/mujoco_mirror`로 실물과 화면을 비교합니다. 손가락이 벌어지는 방향이 같아야 합니다. 90° 다르면 `models/rg2.xml`의 `<body name="base" ... euler="0 0 0">`을 `euler="0 0 1.570796"`으로 고칩니다.
2. 닫은 그리퍼의 플랜지부터 손가락 끝까지를 잽니다. 모델은 **231 mm**입니다. 다르면 같은 줄 `pos`의 z를 고칩니다.
3. 수동 모드에서 슬라이더를 50 mm로 보내고 핑거팁 사이를 잽니다. 약 9 mm 다르면 Compute Box의 Fingertip offset이 빠진 것입니다.
4. 펜던트 속도 10~20%에서 `--pick`을 허공(기본 높이 0.30 m)으로 한 번 돌린 뒤, 부드러운 물체로 상판에서 시험합니다.

| 화면에 나오는 말 | 할 일 |
|---|---|
| `the Jetson has no gripper` | 브리지가 예전 버전이거나 `GRIPPER_IP`가 비어 있음 |
| `gripper ...: connect` / `no Modbus answer` | 허브, 주소, Compute Box 전원 확인 |
| `connection closed` | Modbus는 접속을 하나만 받음. 다른 Modbus 프로그램을 끔 |
| `Modbus error` / `not an RG2` | 케이블과 Quick Changer 체결 확인 |
| `safety switch pressed` | 물체를 치우고 툴바나 웹 화면의 Power cycle을 누름. 잡고 있던 물체가 떨어질 수 있음 |

## 2026-12-18에 확인한 실물 치수

- 그리퍼 방향은 모델과 같습니다(`euler="0 0 0"`). 고정 카메라 사진에 모델을 겹쳐 확인했습니다.
- 전원 없이 멈춘 손가락의 안쪽 폭은 75 mm입니다. 이때 손끝은 닫았을 때보다 22 mm 짧습니다(`fingertipRise`).
- 상판은 로봇 base의 z = 0보다 5~8 mm 낮습니다(`tableHeight`, `ros2_ws/src/ur10_vision/config/wrist_camera.yaml`).
- `models/ur10_cb3.xml`은 이 로봇의 공장 보정값(`models/ur10_calibration.yaml`, `ur_calibration`으로 추출)을 씁니다. 표준 치수로는 플랜지 위치가 5.6 mm 틀렸고, 보정 후에는 펜던트 값과 0.04 mm 이내입니다. **다른 UR10에는 쓸 수 없습니다.**
- 전원 없이 마우스를 감싸고, 손목을 눕혀 상자 입구까지 가는 동작을 실물로 확인했습니다. 같은 날 저녁 Compute Box(192.168.1.1)를 연결해 마우스를 실제로 쥐어 상자에 넣었습니다(1회 성공). 놓을 때 상자가 1~2 cm 밀렸습니다.

## 근거

- [OnRobot UR용 RG2 매뉴얼 v1.17.0](https://media.ecosphere-solutions.de/instructions/de/onrobot/RG2/User_Manual_For_UR_Robots_Quick_Changer_RG2_v1.17.0_EN.pdf): 조립, URCap, 치수, 무게
- [OnRobot Connectivity Guide for Modbus v1.19.0](https://toadyokai.github.io/dobotplus/assets/files/Connectivity%20Guide%20for%20Modbus%201.19.0-cbbc5ec089ea74fd9e145e34f3b87d45.pdf): 장치 주소 65, 레지스터 0(힘)·1(폭)·2(제어)·268(상태)·275(폭), DIP 스위치
- 메시: [tonydle/OnRobot_ROS2_Description](https://github.com/tonydle/OnRobot_ROS2_Description) (MIT, `models/assets/rg2/LICENSE`)
