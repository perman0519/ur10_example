# MacBook 손동작으로 MuJoCo UR10 제어하기

MacBook의 내장 카메라로 UR10 CB3와 OnRobot RG2 V2를 조작합니다. **로컬 시뮬레이션 전용**입니다. 실물 로봇에 명령을 보내는 경로가 없으며 Jetson, ROS 2, Docker, SSH 터널, Foxglove, 외장 깊이 카메라가 필요 없습니다. 영상은 Mac에서만 처리하고 저장하지 않습니다.

## 처음 실행하기

Apple Silicon 네이티브 터미널에서 저장소 루트로 이동합니다. Xcode Command Line Tools가 없다면 먼저 `xcode-select --install`을 실행하세요. 기존 C++ 빌드 환경과 ARM64 Python 3.12가 있으면 설치 단계를 건너뛸 수 있습니다.

```bash
brew install cmake boost eigen glfw nlohmann-json python@3.12
./mac/run_hand_teleop.sh --mock
```

1. 모의 입력으로 먼저 확인합니다. MuJoCo 창에 로봇 한 대와 주황색 공이 보이고 `TRACKING / PAUSED`가 표시되면 **Space**를 누르세요. 팔이 움직이면서 그리퍼가 열리고 닫힙니다. **T**를 누르면 손목도 회전합니다.
2. **Esc**로 종료한 뒤 카메라 모드를 실행합니다.

```bash
./mac/run_hand_teleop.sh
```

3. 손바닥이 카메라를 향하도록 손목부터 손끝까지 화면 중앙에 넣으세요. 거울 화면의 흰 점 21개와 초록색 뼈대, 주황색 중심 십자와 엄지·검지 연결선을 확인하세요.
4. **MuJoCo 창을 클릭하고** 손을 잠시 멈춘 채 **Space**를 누릅니다. 손을 조금씩 위아래, 좌우로 움직입니다. 엄지와 검지를 붙이면 닫히고 벌리면 열립니다. 처음에는 **D**로 깊이를 꺼도 좋습니다.
5. 손이 화면을 벗어나면 제어가 풀립니다. 손을 다시 보여 주고 `TRACKING`이 뜬 뒤 **Space**로 재개하세요. 손을 편한 위치로 옮기려면 먼저 일시정지하고 옮긴 뒤 재개하세요.

카메라 모드는 `mac/hand_tracking/.venv`에 Python 패키지를 설치하고 [공식 Hand Landmarker 모델](https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task)을 `.cache`에 받습니다. 실행할 때 SHA-256을 확인합니다. 확인한 조합은 ARM64 Python 3.12.16, MediaPipe 1.4.0 Tasks, OpenCV contrib 5.1.0.95, NumPy 2.4.6, MuJoCo 4.0.1입니다. Python 경로는 `HAND_PYTHON=/opt/homebrew/bin/python3.12 ./mac/run_hand_teleop.sh`로 지정할 수 있습니다.

기존 CMake 빌드와 Python의 MuJoCo를 우선 사용합니다. 최초 구성 시 기본 Python에서 MuJoCo를 찾지 못하고 `MUJOCO_DIR`도 없으면 전용 가상환경에 MuJoCo 4.0.1을 설치합니다. 첫 설치와 CMake 의존성 다운로드에는 인터넷이 필요합니다. 모의 입력은 Python 표준 라이브러리로 동작하며 카메라, MediaPipe 모델, 카메라 권한을 사용하지 않습니다.

## 키와 표시

| MuJoCo 창에서 누르는 키 | 동작 |
|---|---|
| Space | 활성화 또는 즉시 일시정지. 활성화할 때마다 기준점을 새로 잡습니다. |
| C | 현재 손과 TCP를 새 기준으로 지정합니다. 일시정지 상태에서는 활성화하지 않습니다. |
| R | 초기 관절 자세와 폭 100 mm로 즉시 복귀하고 일시정지합니다. |
| G | 핀치 추종과 현재 폭 유지(HOLD)를 전환합니다. |
| T | 현재 TCP 자세 고정과 상대 Roll을 전환합니다. 기본은 고정입니다. |
| D | 상대 깊이를 켜거나 끕니다. 기본은 켜짐입니다. |
| + 또는 = / - | 이동 감도를 1.2배씩 올리거나 내립니다. 범위는 0.1~3배입니다. |
| Esc | 종료합니다. 카메라 창의 Q 또는 Esc, 터미널의 Ctrl+C로도 종료할 수 있습니다. |

T, D, 감도 변경 시 현재 손과 TCP를 기준으로 다시 맞춥니다. 모드를 바꾸면서 이전 변위가 다시 적용되는 것을 막습니다. 키는 손 제어 창에서만 우선 처리합니다. MuJoCo의 일반 Joint, Control 슬라이더는 손 제어 입력으로 사용하지 않습니다.

- `TRACKING`은 조작할 손을 찾았다는 뜻입니다. `ENABLED`일 때만 움직입니다. `UDP OK / LOST`이면 송신은 계속되고 있지만 유효한 손이 없습니다.
- `TCP m`은 현재 위치, `Target m`과 주황색 공은 손이 가리키는 목표입니다. 속도 제한 때문에 둘 사이에 간격이 생깁니다. `IK error`는 한 제어 주기에서 이동을 시도한 위치와 IK 결과 사이의 거리입니다.
- `XY`는 화면 좌우와 상하 두 방향을 뜻합니다. 로봇의 높이 Z는 계속 바뀝니다. `XYZ`에서 앞뒤가 추가됩니다.
- 모델의 TCP는 **닫힌 손끝 기준**으로 고정됩니다. RG2가 열리면 실제 모델의 손끝이 위로 올라가므로 공과 손끝이 떨어져 보입니다. 폭은 패드 안쪽 간격입니다. [RG2 치수 설명](RG2.md)을 참고하세요.

## 처리 과정과 좌표

```text
FaceTime HD → OpenCV 좌우 반전 → MediaPipe Hand Landmarker (VIDEO)
→ 한 손 선택 → 손바닥 중심·크기·핀치·Roll → EMA → UDP 127.0.0.1
→ HandReceiver → HandControl → Controller::followMarker / solve
→ RG2 폭 적용 → MuJoCo 순기구학·충돌 검사 → Viewer
```

Python은 최대 두 손을 검출합니다. 처음에는 좌우 손 분류 점수가 높은 손을 고릅니다. 이후 같은 쪽 손 가운데 중심, 크기, 각도가 직전 프레임에 가까운 후보가 하나일 때만 추적합니다. 후보가 사라지거나 모호하면 한 번 이상 LOST를 보냅니다. 손가락 끝을 제외하고 손목과 네 손가락 뿌리(0, 5, 9, 13, 17)의 평균을 냅니다. 거울 영상에서 x는 오른쪽, y는 아래쪽으로 증가합니다.

거리와 각도는 화면 종횡비를 보정한 좌표 `(x, y × 높이 / 너비)`로 계산합니다. 두 길이 중 덜 짧아진 쪽을 사용해 손바닥을 기울일 때의 오차를 줄입니다.

```text
size  = max(distance(0, 9), 1.12 × distance(5, 17))
pinch = distance(4, 8) / size
width = 0.1 m × clamp((pinch - pinch_closed) / (pinch_open - pinch_closed), 0, 1)

target = tcp0 + gain × (right   × (x - x0)
                      + up      × (y0 - y)
                      + forward × (size / size0 - 1))
```

`tcp0`, `x0`, `y0`, `size0`는 활성화하거나 기준을 재설정한 순간의 값입니다. 손을 같은 자리에 두면 목표가 더 멀어지지 않습니다. 깊이를 끄면 마지막 항을 생략합니다. 손이 카메라에 가까워질수록 크기가 커져 가상 장면 안쪽으로 전진합니다.

기존 뷰어의 방위각 -60°, 고도 -20°를 사용합니다. 수평면에서 화면 오른쪽은 `(sin az, -cos az, 0)`, 장면 안쪽은 `(cos az, sin az, 0)`입니다. 위쪽은 베이스의 +Z입니다. 기본값에서 오른쪽으로 영상 폭의 10%를 움직이면 오른쪽으로 10 cm, 위로 높이의 10%를 움직이면 위로 6.5 cm 이동합니다. 손 크기가 20% 커지면 7 cm 전진합니다. 마우스로 뷰를 돌려도 이 기준축은 그대로입니다.

Roll은 손목에서 중지 뿌리로 향하는 벡터로 구합니다. 영상에서 위를 향할 때 0이며 시계 방향이 양수입니다. ±π 경계를 지날 때 짧은 방향의 각도 차를 누적하고 기준 자세의 쿼터니언에 도구 로컬 Z축 회전을 곱합니다. 상대 회전은 ±90° 이내입니다. 급격한 방향 반전은 추적 손실 또는 정지로 처리합니다. Pitch와 Yaw는 고정됩니다.

## 안정화와 한계

- 각 입력을 `α = 1 − exp(−Δt / τ)`인 지수 이동 평균(EMA)으로 평활화합니다. Roll은 원형 각도 차를 씁니다. 추적이 끊기면 이전 필터 상태를 버립니다.
- C++에서 작업영역으로 목표를 제한하고, 직전 목표와의 차이가 2 mm 미만이면 유지합니다. TCP 속도와 가속도는 벡터 크기로 제한합니다. 그리퍼 폭에도 별도의 변화율 제한을 적용합니다.
- 현재 관절각에서 기존 감쇠 최소제곱 IK를 시작합니다. 같은 제어 주기 안에서 `checkTarget()`으로 관절 범위, 손끝과 손목 높이, 자체 충돌, 테이블과 벽을 확인합니다. 수렴 실패, 한 주기 관절 변화 2° 초과, 충돌 시 직전 관절과 폭을 복원하고 정지합니다. 검사를 통과한 자세만 뷰어에 반영합니다.
- 기존 제어 장면에서 실물 표시용 모델을 숨기고 충돌 검사를 받는 모델 하나를 원래 재질로 표시합니다. 관절과 그리퍼를 기구학적으로 배치합니다. 물체 파지력이나 접촉 동역학은 시뮬레이션하지 않습니다.
- 단안 RGB 영상은 절대 거리를 제공하지 않습니다. 랜드마크 z는 깊이 제어에 쓰지 않습니다. 손목 기울기, 손가락 가림, 원근과 조명에 따라 추정 크기나 핀치가 달라질 수 있습니다. 손이 겹치면 동일한 사람의 손인지 보장할 수 없습니다.
- Tasks에서 검출·손 존재·추적에 각각 최소 신뢰도를 설정합니다. 결과 API가 프레임별 추적 점수를 별도로 반환하지 않아 화면과 UDP의 `confidence`에는 좌우 손 분류 점수를 씁니다. 이 점수와 기하 조건을 추가로 검사합니다.

## 설정 조정

[config.json](../mac/hand_tracking/config.json)을 고친 뒤 다시 실행합니다. 벡터의 순서는 로봇 베이스의 X, Y, Z이며 길이 단위는 m입니다.

| 설정 | 기본값과 조절 방법 |
|---|---|
| `camera`, `fps`, `control_hz` | 카메라 번호 0, 요청 30 fps, 제어 목표 60 Hz. 실제 속도는 장치와 부하에 따라 달라집니다. |
| `port`, `timeout_ms`, `min_confidence` | 9876, 200 ms, 0.6. 인식이 자주 끊기면 먼저 밝기와 손의 방향을 확인하세요. |
| `right`, `up`, `forward` | 각 벡터의 길이가 감도입니다. 방향을 뒤집으려면 세 성분의 부호를 모두 바꾸세요. 축을 바꾸려면 두 벡터를 교환하세요. |
| `depth_enabled`, `roll_enabled`, `roll_speed` | true, false, 1.2 rad/s. 깊이 오차가 크면 D로 끄거나 forward를 줄이세요. |
| `ema_seconds` | x·y 0.055초, 크기 0.10초, Roll 0.08초, 핀치 0.06초. 떨리면 키우고 느리면 줄이세요. 0은 평활화를 끕니다. |
| `dead_zone`, `max_speed`, `max_acceleration` | 0.002 m, 0.2 m/s, 0.8 m/s². 손 떨림만 줄이려면 dead_zone부터 조절하세요. |
| `workspace_min`, `workspace_max` | 각 축의 하한과 상한입니다. 초기 TCP 약 (-0.553, -0.018, 0.387)을 포함해야 합니다. 범위 안에서도 IK나 충돌 검사가 거부할 수 있습니다. |
| `pinch_closed`, `pinch_open`, `grip_speed` | 0.12, 1.05, 0.12 m/s. 카메라 화면의 Pinch를 보고 손을 붙였을 때와 편하게 벌렸을 때의 값으로 맞추세요. |

## UDP 형식

IPv4 루프백으로 프레임마다 UTF-8 JSON 한 개를 전송합니다. 다음은 형식 예시입니다. 재생할 때는 현재 시각과 증가하는 순번을 넣어야 합니다.

```json
{"version":1,"seq":123,"timestamp":12345.678,"track":100,"tracking":true,"confidence":0.98,"hand":{"x":0.52,"y":0.43,"palm_scale":0.21,"roll":0.15,"pinch_ratio":0.62}}
```

- `seq`는 음이 아닌 정수입니다. 송신 시작 시 `time.monotonic_ns()`로 초기화합니다. `timestamp`는 캡처 직후의 Python `time.monotonic()` 초 단위입니다. macOS 수신기는 같은 시간 기준인 `CLOCK_UPTIME_RAW`를 사용합니다.
- `tracking=false`이면 `hand=null`과 `confidence=0`을 보냅니다. 선택 필드 `track`은 손을 놓치면 바뀝니다. 손실 패킷 자체가 누락돼도 다음 패킷에서 제어를 해제합니다.
- x, y와 confidence는 0~1, palm_scale은 0.025~0.65, roll은 −π~π 라디안, pinch_ratio는 0~3입니다.
- 비차단 소켓에서 최신 유효 표본만 사용합니다. 중간에 손실이 있었다면 정지 상태를 유지합니다. 2048바이트 초과, 잘못된 JSON, 비정상 수치, 중복·역순, 오래된 패킷을 버립니다. 수신 시각과 표본 시각 모두 확인하며 유효 패킷 없이 200 ms가 지나면 정지합니다.

## 수동 빌드와 테스트

기존에 `python3 -c 'import mujoco'`가 되는 환경에서 실행합니다. 전용 환경에 MuJoCo를 준비하려면 먼저 `./mac/hand_tracking/setup.sh --mujoco`를 실행하고 `export PATH="$PWD/mac/hand_tracking/.venv/bin:$PATH"`를 사용합니다.

```bash
./mac/hand_tracking/setup.sh
cmake -S mac/cpp -B mac/cpp/build -DBUILD_TESTING=ON
cmake --build mac/cpp/build -j6
ctest --test-dir mac/cpp/build --output-on-failure
python3 -m unittest discover -s mac/hand_tracking -v
```

테스트는 GUI와 카메라 없이 실행됩니다. C++은 실제 MuJoCo 장면에서 방향, 폭, Roll, 속도, 가속도, 정지, 복구, 충돌, 관절 한계와 루프백 UDP를 검사합니다. Python은 합성 랜드마크로 중심과 핀치의 독립성, 거리 정규화, 두 손 선택, 필터, 송신을 검사합니다.

통신 중단을 직접 보려면 터미널 두 개에서 각각 `mac/cpp/build/mujoco_hand`와 `python3 mac/hand_tracking/mock_hand.py`를 실행합니다. Space로 움직인 뒤 송신 터미널에서 Ctrl+C를 누르세요. `LOST / PAUSED / TIMEOUT`이 뜨고 마지막 자세가 유지됩니다. 송신기를 다시 실행해도 Space를 누르기 전까지 움직이지 않아야 합니다. 통합 스크립트는 한 프로그램이 종료되면 다른 프로그램도 정리합니다.

## 문제 해결

- **카메라가 열리지 않음** — 시스템 설정 → 개인정보 보호 및 보안 → 카메라에서 실행한 터미널 또는 IDE를 허용하고 앱을 완전히 종료한 뒤 다시 실행하세요. 다른 앱이 카메라를 사용 중인지, 외부 카메라 연결로 번호가 바뀌었는지도 확인하세요.
- **UDP bind 오류** — 같은 포트를 쓰는 뷰어가 있는지 확인하세요. 필요하면 `port`를 바꾸고 양쪽을 재시작하세요.
- **TRACKING인데 정지** — MuJoCo 창에 포커스를 두고 Space를 누르세요. 손실 이후에는 자동 재개하지 않습니다.
- **Workspace limit** — 목표가 작업영역 경계에 있습니다. 손을 되돌리거나 C로 현재 위치를 새 기준으로 잡으세요.
- **IK failed 또는 collision** — 마지막 유효 위치에서 멈춥니다. 손을 중립으로 가져와 Space를 누르고 반대 방향으로 이동하거나 R로 초기화하세요.
- **모델 다운로드 또는 빌드 실패** — 인터넷 연결, Xcode 도구와 Homebrew 패키지, Python의 ARM64 여부를 확인하세요. `./mac/hand_tracking/setup.sh`로 모델을 다시 검증할 수 있습니다.
