# UR10 + Ubuntu PC 제어 시스템 인수인계

작성: 2026-12-10. 이 문서만 읽고 로봇을 켜서 데모까지 돌릴 수 있게 쓰는 것이 목표입니다.
명령어별 세부 설명은 `README.md`에 있고, 여기서는 **순서, 현재 상태, 주의할 점, 다음 할 일**을 정리합니다.

---

## 0. 인수받자마자 확인할 것

1. **README 맨 위와 "안전 주의"의 "읽기 전용" 문구는 예전 내용입니다.** 지금은 PC에서 로봇에 동작 명령을 보냅니다.
2. **`ubuntu` 브랜치는 macOS 구성을 Ubuntu 24.04용으로 옮긴 것입니다.** 아래 "되는 것"은 macOS에서 실제 로봇으로 확인한 내용이고, Ubuntu에서는 아직 실제 로봇으로 확인하지 않았습니다.
3. **3D 물체 모델과 YOLO 가중치는 git에 없습니다.** 새 컴퓨터라면 6장의 준비 단계를 먼저 하세요.

---

## 1. 무엇을 하는 시스템인가

Ubuntu 24.04 PC 한 대로 실제 UR10을 MuJoCo 화면에서 보고 조종합니다. 웹캠으로 상판 위 물체를 찾아 로봇을 그 위로 보낼 수도 있습니다. 라즈베리 파이는 고장 나서 쓰지 않습니다.

```
[UR10 CB3 192.168.0.100] ──랜선 직결── [Ubuntu PC 이더넷 192.168.0.20]
  펜던트: External Control 프로그램         │
                                          ├─ Docker (ROS 2 Jazzy)
                                          │    driver: ur_robot_driver (포트 32001~32004)
                                          │    bridge: ros/ur_udp_bridge.py
                                          │       → UDP 9870: 관절 값·상태를 호스트로
                                          │       ← UDP 9871: 호스트에서 동작 명령
                                          └─ 호스트 (Ubuntu)
                                               linux/mujoco_control.py           : 화면·계획·충돌 검사·명령
                                               linux/vision_yolo.py              : 웹캠 → 물체 위치 → UDP 9872
```

**되는 것 (실제 로봇에서 확인)**

| 기능 | 명령 |
|---|---|
| 실제 로봇 자세를 MuJoCo에 실시간 표시 | `python linux/mujoco_control.py` (보기만: `linux/mujoco_mirror.py`) |
| 슬라이더나 주황 공 드래그(IK)로 목표를 정하고 Enter로 이동 | `python linux/mujoco_control.py` |
| 보내기 전 충돌 검사 (자기 충돌, 바닥, `models/workspace.xml` 장애물) | 모든 모드에 자동 적용 |
| 사인파 데모 | `--demo` |
| 픽앤플레이스 흉내 데모 (그리퍼 없음, 정지 + 가상 상자) | `--pick` |
| 웹캠으로 물체를 찾아 그 위로 내려가기 (27종) | `vision_yolo.py` + `--vision` |
| 인식된 물체를 MuJoCo에 3D 모델로 표시 | `--vision` |
| Gazebo 시뮬레이션에서 목표 자세로 이동하고 오차 측정 | README 6단계 |

**아직 없는 것**: 그리퍼. 집는 동작은 전부 흉내뿐입니다.

---

## 2. 장비와 고정 설정

| 항목 | 값 | 메모 |
|---|---|---|
| 로봇 | UR10 CB3, URSoftware 3.15.7 | |
| 로봇 IP | 192.168.0.100 / 255.255.255.0 | 펜던트에서 고정 주소 |
| PC 이더넷 IP | 192.168.0.20 / 255.255.255.0, 게이트웨이 비움 | `nmcli` 연결 `ur10` (README 0단계) |
| 펜던트 프로그램 | `/programs/cmc.urp` | External Control 노드 하나가 든 프로그램 |
| External Control URCap | **1.0.5** | 1.0.6은 CB3에 설치가 안 됨 (Java 버전 문제) |
| URCap 설정 | Host IP 192.168.0.20, **Port 32002** | UR 기본값 50002가 아님 (아래 참고) |
| 펜던트 설치 탭 | EtherNet/IP, PROFINET **끔** | 켜져 있으면 드라이버가 속도 슬라이더 권한을 못 얻고 종료됨 |
| 카메라 | Logitech C920, 1920×1080 | 위치를 옮기면 좌표 보정을 다시 해야 함 (5장) |
| 상판 마커 | ArUco DICT_4X4_50, id 0~3, 80 mm | `docs/aruco_markers_A4.pdf` |

포트를 32001~32004로 바꾼 이유: UR 기본 포트(50001~50004)가 OS가 나가는 연결에 쓰는 임시 포트 범위(macOS 49152~65535, Linux 32768~60999) 안에 있어서, macOS에서 가끔 Docker가 포트를 열지 못했습니다. 펜던트 URCap이 32002로 설정돼 있어 Ubuntu에서도 그대로 씁니다.

---

## 3. 매일 시작하는 순서

1. 랜선을 연결하고 로봇 전원을 켭니다. 펜던트에서 **ON → START**로 브레이크를 풉니다.
2. Docker 데몬이 떠 있는지 확인합니다(`systemctl is-active docker`). 꺼져 있으면 다음 단계 스크립트가 `sudo systemctl start docker`로 켭니다.
3. 저장소 폴더에서:
   ```bash
   ./restart_robot.sh --play
   ```
   - 로봇 ping, 로봇 상태(RUNNING/NORMAL)를 확인합니다.
   - 드라이버와 브리지 컨테이너를 새로 띄웁니다.
   - 관절 데이터가 들어올 때까지 기다립니다. `live data OK: joint_states 125 Hz`가 나와야 합니다.
   - `--play`: 펜던트 프로그램을 원격으로 Play합니다. 빼면 펜던트에서 직접 Play를 누릅니다.
   - **한 번에 하나만** 실행하세요. 두 개가 겹치면 "No such container" 오류가 납니다.
4. 원하는 모드를 실행합니다 (4장).
5. 처음 몇 번은 **펜던트 속도 슬라이더를 30~50%**로 낮추고 비상정지 버튼을 손에 두세요. 지금 최고 속도가 빠릅니다 (115°/s).

화면 왼쪽 위에 `LIVE`, `program RUNNING`이 보이면 준비된 것입니다.

---

## 4. 모드별 사용법

**Enter = 로봇에 보내기, Space = 즉시 정지.**
펜던트 프로그램이 멈춰 있을 때 Enter를 누르면 먼저 프로그램을 원격으로 Play하고, 한 번 더 Enter를 눌러야 움직입니다.

### 수동 제어
```bash
python linux/mujoco_control.py
```
- 불투명 로봇 = 실제 로봇, 반투명 초록 로봇 = 목표 자세. 목표가 충돌하거나 너무 낮으면 빨갛게 변하고 Enter가 거부됩니다.
- 목표 정하기:
  - 오른쪽 패널 Control의 슬라이더
  - 주황 공을 더블클릭한 뒤 Ctrl + 오른쪽 드래그(이동), Ctrl + 왼쪽 드래그(회전)
- `` ` `` 키를 누르면 목표가 현재 자세로 돌아갑니다.

### 데모
```bash
python linux/mujoco_control.py --demo                     # 현재 자세 주변 사인파, ±15°, 30초
python linux/mujoco_control.py --pick --at -0.70,-0.16,0.30 --turn 90 --cycles 3
```
`--pick`: 수직으로 내려가서 정지("잡기") → 올라감 → 베이스 회전 → 내려놓기를 반복합니다. 기본값이면 3사이클에 약 1분 걸립니다.

### 비전 (터미널 2개)
```bash
python linux/vision_yolo.py                     # 터미널 1: 웹캠 + YOLO, 27종 인식
python linux/mujoco_control.py --vision       # 터미널 2
```
- 인식된 물체가 MuJoCo 상판 위에 3D 모델로 나타납니다. 로봇이 갈 목표 아래에는 분홍 판이 깔립니다.
- **갈 물체 고르기**: 터미널 2에 입력하고 Return을 누릅니다.
  - `2` → 창 오른쪽 위 목록의 2번 물체
  - `cup` → 컵 중 신뢰도가 가장 높은 것
  - `any` → 종류 상관없이 신뢰도가 가장 높은 것
- Enter를 누르면 로봇이 손목을 물체의 긴 변에 맞춰 물체 위로 간 뒤, 물체 윗면 5 cm 위까지 수직으로 내려가 **그 자리에 멈춥니다**. 다음 물체로 갈 때는 먼저 수직으로 올라간 뒤 이동합니다.
- 옵션:
  - `--hover`: 멈추는 높이 (기본 0.05 m)
  - `--approach`: 수직으로 내려가는 길이 (기본 0.15 m)
  - `--go-back`: 내려갔다가 원래 자세로 돌아옴
  - `--target cup`: 처음부터 갈 종류 지정
- 인식 대상을 줄이려면 `vision_yolo.py --classes "cup,bottle"`을 씁니다. PC가 버거우면 `--imgsz 960`으로 낮추세요 (7장 참고).

---

## 5. 보정 데이터 (언제 다시 해야 하나)

| 파일 | 내용 | 다시 해야 할 때 | 방법 |
|---|---|---|---|
| `models/camera_c920.json` | 렌즈 보정 (초점거리, 왜곡). 결과 rms 0.27 px | 카메라를 바꿀 때만 | `python linux/calibrate_camera.py`, ChArUco 보드 `docs/charuco_A4.pdf` |
| `models/camera_extrinsic.json` | 카메라↔로봇 좌표 관계. 마커 오차 3~6 mm | **카메라나 상판을 조금이라도 옮겼을 때** | `python linux/calibrate_extrinsic.py` |

**좌표 보정 순서** (`calibrate_extrinsic.py`):
1. 상판 네 모서리 근처에 마커 0~3을 붙입니다.
2. 펜던트로 플랜지 중심을 마커 0 중심 바로 위(100 mm 이하)에 가져간 뒤 키보드 `0`을 누릅니다. 1~3번도 같은 방식으로 합니다.
3. 팔을 화면 밖으로 빼고 `c`를 누릅니다.

로봇 관절 데이터가 살아 있어야(`LIVE`) 기록됩니다. 오차가 10 mm를 넘으면 다시 하세요.

---

## 6. 새 컴퓨터에서 준비하기

1. Docker 이미지를 빌드합니다: `docker compose build`
2. 파이썬 패키지를 설치합니다. 아래는 macOS에서 쓰던 버전입니다. Ubuntu에서는 venv를 만들어 설치하세요(24.04 시스템 파이썬에 직접 `pip install`은 막혀 있음).

   | 패키지 | 버전 |
   |---|---|
   | numpy | 2.4.6 |
   | opencv-contrib-python | 5.1.0 |
   | mujoco | 4.0.1 |
   | torch | 2.7.0 |
   | ultralytics | 8.4.226 |

   numpy는 **2.5 미만**으로 고정하세요. 2.5로 올라가면 scipy와 충돌합니다.
3. YOLO 가중치: `models/yolo/yolo11s-seg.pt`. ultralytics에서 받으면 됩니다. `.gitignore`에 들어 있어 git에는 없습니다.
4. 3D 물체 모델: `python tools/fetch_object_assets.py` (약 80 MB, 한 번만). 모델이 없어도 `--vision`은 동작하고 분홍 상자로만 표시됩니다.

---

## 7. 자주 생기는 문제

| 증상 | 원인 | 해결 |
|---|---|---|
| 화면에 `NO DATA` 또는 `FROZEN` | PC가 절전에서 깨거나 Docker가 재시작되면 드라이버가 로봇 데이터를 놓침. 로봇을 재부팅해도 같음 | `./restart_robot.sh --play` |
| 동작 중 멈추고 펜던트 프로그램도 꺼짐 (로그에 `path tolerance violation` → `Connection to reverse interface dropped`) | PC가 바빠서(YOLO + MuJoCo + Docker) 드라이버가 잠깐 멈춤. 펜던트 프로그램에 Loop를 넣어도 해결되지 않음 | Enter 두 번 (자동 Play 후 전송). 자주 생기면 YOLO를 `--imgsz 960`으로 |
| 드라이버 프로세스가 죽음 (로그에 `process has died ... exit code -11`) | 위와 같은 상황이 심할 때 | `./restart_robot.sh --play` |
| `restart`만 했더니 브리지가 "Network is unreachable" | 브리지가 드라이버의 옛 네트워크에 붙어 있음 | 항상 `up -d --force-recreate` 사용 (스크립트가 이렇게 함) |
| 드라이버 로그 `speed_slider_mask is currently controlled by another RTDE client` | 펜던트의 EtherNet/IP가 켜져 있음 | 설치 탭에서 끄고 저장한 뒤 재시작 |
| `calibration parameters ... don't match` | 로봇 개체별 보정값을 안 씀 | 동작에는 문제없음. 무시 |
| 인식된 물체 크기가 실제보다 큼 (약 25%) | 카메라가 멀리서 비스듬히 봐서 옆면까지 잡힘 | 위치와 방향은 쓸 만함. 크기는 참고용 |

로그 보기: `docker logs --tail 50 ur10_driver`, `docker logs --tail 5 ur10_bridge`. 브리지는 5초마다 `joint_states N Hz | goal | 메시지`를 찍습니다. 125 Hz 근처가 정상입니다.

---

## 8. 설정값과 이유 (`.env`)

| 값 | 설정 | 이유 |
|---|---|---|
| `MAX_JOINT_VEL` | 2.0 rad/s (115°/s) | UR10 하드웨어 최대(베이스·어깨 120°/s) 바로 아래. 사용자 요청으로 34°/s에서 올림. 위험하면 낮추세요 |
| `MIN_DURATION` | 1.0 s | 짧은 이동의 최소 시간 |
| `PATH_TOLERANCE` | 0.5 rad | 계획보다 이만큼 뒤처지면 중단. 드라이버 기본값 0.2로는 빠른 속도에서 Docker가 0.1초만 멈춰도 중단돼서 늘림 |
| `ROBOT_RECEIVE_TIMEOUT` | 0.2 s | 로봇이 드라이버 명령을 이 시간 안에 못 받으면 프로그램을 끔. 기본값 40 ms는 Docker가 잠깐 멈출 때 너무 짧음 (`ros/start_driver.sh`가 xacro를 고쳐서 넘김) |
| `REQUIRE_PROGRAM` | true | 펜던트 프로그램이 실행 중일 때만 동작 명령을 받음 |

속도 계획은 호스트 쪽에서 이 제한의 0.9배(`--speed`)로 합니다. 브리지는 받은 궤적이 제한을 넘으면 거부하고, 펜던트 속도 슬라이더 비율이 그 위에 다시 곱해집니다.

---

## 9. 파일 지도

| 경로 | 역할 |
|---|---|
| `restart_robot.sh` | 데이터가 끊겼을 때 복구 (3장) |
| `.env` | IP, 포트, 속도 제한 |
| `docker-compose.yml`, `docker/` | 드라이버·브리지 컨테이너 (Gazebo는 `--profile gz`) |
| `ros/start_driver.sh` | 드라이버 실행 (포트 32001~32004, 수신 타임아웃) |
| `ros/ur_udp_bridge.py` | ROS 2 ↔ 호스트 UDP. 속도 제한, 범위 검사, 프로그램 실행 여부 확인 |
| `linux/mujoco_control.py` | 메인 앱: 화면, IK, 충돌 검사, 모드, 비전 수신, 펜던트 자동 Play |
| `linux/pick_demo.py` | `--pick`, `--vision` 궤적 계획 (IK, 수직 이동, 부드러운 시작·정지) |
| `linux/mujoco_mirror.py` | 보기 전용 미러 |
| `linux/vision_yolo.py` | YOLO 분할 → 물체 위치·방향·크기(로봇 좌표) → UDP 9872 |
| `linux/vision_aruco.py` | 카메라 열기, 렌즈 보정 불러오기, ArUco 검출 (공용) |
| `linux/calibrate_camera.py`, `linux/calibrate_extrinsic.py` | 렌즈 보정, 카메라↔로봇 보정 |
| `models/ur10_cb3.xml` | UR10 모델 (공식 메시, 기구학 검증 완료) |
| `models/ur10_control_scene.xml` | 실제 로봇 + 목표 로봇 + 표시용 물체가 든 장면 |
| `models/workspace.xml` | 충돌 검사용 주변 장애물. 책상 등을 여기에 추가 |
| `models/assets/objects/` | 27종 물체 3D 모델 (`manifest.json`만 git에 있음) |
| `tools/` | 물체 모델 다운로드, 마커·보드 PDF 생성, UR 메시 변환 |
| `ros/gz_*` | Gazebo 시나리오 (README 6단계) |
| `docs/UR10_MuJoCo_Control_Report.pdf` | 영어 기술 보고서 (구조, 경로 계획, 충돌 검사, 모델 출처) |

---

## 10. 다음에 할 일 후보

추천하는 순서대로 적었습니다.

1. **양팔 시뮬레이션**: MuJoCo에 UR10 두 대를 놓고 협업 데모를 만듭니다. 참고: CoRL 2026 RoboEval 1위 해법 (arXiv 2611.11464, MuJoCo, VR 원격 조종 시범 + 강화학습).

---

## 11. 안전

- 지금 속도 제한은 하드웨어 최대에 가깝습니다. 사람이 작업 반경 안에 있으면 슬라이더를 낮추세요.
- 충돌 검사는 MuJoCo 모델 기준입니다. `workspace.xml`에 없는 물건(새로 놓은 상자, 사람)은 모릅니다. 비전으로 인식한 물체도 충돌 검사에는 들어가지 않습니다.
- 비전 모드의 물체 높이는 종류별 평균값을 가정합니다 (`vision_yolo.py`의 `HEIGHTS`). 실제로 더 높은 물체면 로봇이 예상보다 가까이 내려갑니다. 새 물체로 처음 할 때는 `--hover`를 크게 주세요.
- 이상하면 **Space** 또는 펜던트 비상정지.  
