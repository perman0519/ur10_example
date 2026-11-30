# UR10 CB3 ↔ MacBook (Docker ROS 2 Jazzy) ↔ MuJoCo

실제 UR10(CB3)의 관절 값을 ROS 2 드라이버로 받아서 맥북의 MuJoCo(공식 메시)에 실시간으로 미러링합니다.
**읽기 전용**이라 로봇에 동작 명령을 보내지 않습니다.

```
[UR10 CB3 192.168.0.100] ──랜선── [MacBook 이더넷 192.168.0.20]
  External Control URCap             ├─ Docker: ur_robot_driver + ur_udp_bridge ⇄ UDP 9870(상태) / 9871(명령)┐
                                     └─ macOS:  mac/mujoco_mirror.py (mjpython)  ◀───────────────────┘
```

| 항목 | 값 |
|---|---|
| 로봇 | UR10 CB3, URSoftware 3.15.7 |
| 로봇 IP | 192.168.0.100 / 255.255.255.0 |
| 맥 이더넷 IP | 192.168.0.20 / 255.255.255.0 |

IP를 바꾸려면 `.env` 파일을 수정하세요.

---

## 0단계: 랜 연결과 네트워크 설정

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

- 모델 파일은 `models/ur10_cb3.xml`이고, 공식 `Universal_Robots_ROS2_Description`의 ur10 메시를 적용했습니다(BSD-3, `models/assets/ur10/LICENSE`).
- 모델만 따로 열어 슬라이더로 관절을 움직여 보려면:
  ```bash
  mjpython -m mujoco.viewer --mjcf models/ur10_cb3.xml
  ```
- 메시를 다시 만들어야 할 때: `python3 -I tools/convert_ur_meshes.py models/assets/ur10` (`pip install trimesh pycollada` 필요)

## 2단계: Docker로 ROS 2 드라이버 실행

### 펜던트에 External Control URCap 설치 (처음 한 번만)
1. <https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap/releases>에서 `externalcontrol-x.x.x.urcap` 파일을 받아 USB 메모리에 복사합니다.
2. 펜던트에서 로봇 설정 → URCaps → `+` → USB 안의 파일을 선택하고 재시작합니다.
3. 설치(Installation) 탭 → External Control에서 **Host IP `192.168.0.20`**, **Port `32002`**를 입력합니다.
   - 기본값 50002가 아닙니다. UR 기본 포트(50001~50004)는 macOS의 임시 포트 범위와 겹쳐서 Docker가 포트를 열지 못하는 일이 생기기 때문에, 이 구성에서는 32001~32004를 씁니다.
4. 새 프로그램을 만들고 구조 → URCaps → **External Control** 노드를 추가한 뒤, 이름을 정해 저장합니다(예: `ros.urp`).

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
mjpython mac/mujoco_mirror.py           # Docker 브리지에서 관절 값을 받아 미러링
mjpython mac/mujoco_mirror.py --demo    # 로봇도 Docker도 없이 동작 확인
```
터미널에 1초마다 수신 속도(Hz), 관절 각도, TCP 위치(mm)와 회전 벡터가 출력됩니다.
펜던트에서 로봇을 수동으로 조그하면 MuJoCo 모델도 똑같이 움직여야 하고, TCP 값은 펜던트의 이동 탭(툴 = 플랜지, TCP 오프셋 0 기준) 값과 맞아야 합니다.

## 4단계: MuJoCo에서 로봇 제어 (맥)

```bash
mjpython mac/mujoco_control.py     # mujoco_mirror.py와 같은 포트를 쓰므로 동시에 실행하지 마세요
```
- 화면에 로봇이 두 대 보입니다. **불투명한 로봇은 실제 로봇**이고, **반투명 초록 로봇은 목표 자세**입니다.
- 목표 자세는 두 가지 방법으로 정합니다.
  - **슬라이더:** 오른쪽 패널의 Control에서 pan, lift, elbow, wrist1~3을 조절합니다.
  - **끝단 드래그(IK):** 주황 공을 **더블클릭**(Ctrl 없이)으로 선택하면 공이 밝게 강조됩니다. 그다음 **Ctrl을 누른 채 오른쪽 버튼으로 드래그**하면 이동하고(Shift를 함께 누르면 수평면에서 이동), **Ctrl을 누른 채 왼쪽 버튼으로 드래그**하면 회전합니다. 트랙패드에서 오른쪽 버튼 드래그는 Ctrl을 누른 채 두 손가락으로 누르고 끌면 됩니다. 마우스를 쓰는 편이 훨씬 편합니다.
- 키 조작

  | 키 | 동작 |
  |---|---|
  | **Enter** | 목표 자세를 로봇에 전송합니다. 전송할 때만 로봇이 움직입니다. |
  | **Space** | **정지.** 진행 중인 이동을 취소하고 그 자리에서 멈춥니다. |
  | **`** (1 왼쪽 키) | 목표 자세를 실제 로봇의 현재 자세로 되돌립니다. |

### 데모 움직임 보내기 (`--demo`)
```bash
mjpython mac/mujoco_control.py --demo                    # 기본: ±15°, 30초
mjpython mac/mujoco_control.py --demo --amp 10 --duration 20
```
- `mujoco_mirror.py --demo`와 같은 사인파 움직임이지만, **현재 자세를 중심으로** 흔듭니다. 처음에 HOME 자세로 크게 이동하지 않습니다.
- 초록 목표 로봇이 같은 움직임을 계속 반복해서 미리 보여줍니다. 주변 물체에 닿지 않는지 확인한 뒤 **Enter**를 누르면 로봇이 한 번 재생합니다. **Space**를 누르면 정지합니다.
- 처음과 마지막 3초는 서서히 커지고 작아지는 구간이라, 로봇은 정지 상태에서 시작해 **시작 자세로 돌아와 멈춥니다.**
- 진폭은 최대 25°, 길이는 8~120초까지 설정할 수 있습니다. 최고 속도는 ±15°일 때 약 7°/s이고, 여기에 펜던트 속도 슬라이더 비율이 곱해집니다.
- 브리지는 궤적의 모든 점을 다시 검사합니다. 관절 범위와 구간별 속도(`MAX_JOINT_VEL`)를 확인하고, 시작점이 현재 자세에서 1° 넘게 떨어져 있거나 끝이 정지 상태가 아니면 거부합니다. 맥에서는 모든 점에 대해 높이(`--zmin`)를 검사합니다.

### 픽앤플레이스 데모 (`--pick`, 3~5분)
```bash
mjpython mac/mujoco_control.py --pick                          # 기본: 2사이클, 약 3.7분
mjpython mac/mujoco_control.py --pick --cycles 3               # 약 5.3분
mjpython mac/mujoco_control.py --pick --at -0.70,-0.16,0.30 --turn 90 --lift 0.15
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
- 수직 이동 최고 속도는 `--zspeed`(기본 0.03 m/s, 최대 0.1)입니다. `--lift`를 크게(최대 0.6 m) 잡으면 시간이 길어지니 같이 올리세요. 예: `--lift 0.55 --zspeed 0.06`은 2사이클에 약 5.3분입니다.
- 관절 속도는 브리지 제한(15°/s)의 `--speed`(기본 0.7)배로 계획합니다. 여기에 펜던트 속도 슬라이더 비율이 다시 곱해집니다. 슬라이더를 낮추면 데모가 그만큼 느려지고 길어집니다.
- 전체 길이는 350초 이하여야 합니다(브리지 제한 360초). 길면 `--cycles`를 줄이세요.
- 미리보기, Enter 재생, Space 정지는 `--demo`와 같습니다. 왼쪽 아래에 현재 단계(예: `cycle 1/2: lift`)가 표시됩니다.

### 안전장치
- 전송 전에 맥에서 검사합니다. 로봇 데이터가 들어오고 있는지, 펜던트 프로그램이 실행 중인지, 손목과 플랜지가 베이스 기준 높이 `--zmin`(기본 50 mm)보다 위에 있는지 확인합니다.
- 브리지에서도 독립적으로 검사합니다. 관절 범위를 확인하고, **최대 15°/s, 최소 2초**로 시간을 늘려서 보냅니다. 펜던트 프로그램이 실행 중이 아니면 거부하고, 이동 중에 오는 새 명령도 거부합니다.
- 실제 속도는 위 속도에 **펜던트 속도 슬라이더 비율**을 곱한 값입니다. 처음에는 10~20%로 시작하세요.
- 제한값은 `.env`의 `MAX_JOINT_VEL`, `MIN_DURATION`에서 바꿀 수 있습니다. 바꾼 뒤에는 `docker compose up -d`로 다시 시작하세요.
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

## 안전 주의
- 지금 구성은 읽기 전용이지만, 드라이버가 연결된 상태에서는 ROS에서 로봇을 움직일 수 있습니다. 확인되지 않은 명령은 보내지 마세요.
- 나중에 명령을 보낼 때는 펜던트의 속도 슬라이더를 10~20%로 낮추고, 비상정지 버튼에 손이 닿는 곳에서 시작하세요.

## 문제 해결
| 증상 | 확인할 것 |
|---|---|
| ping 실패 | 맥 이더넷 IP와 서브넷, 펜던트가 고정 주소인지, 랜선 |
| 펜던트에서 External Control이 "Connection refused" | `docker compose up`이 먼저 실행됐는지, URCap Host IP가 192.168.0.20이고 Port가 32002인지, 맥 방화벽 |
| MuJoCo에 `NO DATA` | `docker compose logs bridge`에서 joint_states Hz가 0이 아닌지, `.env`의 UDP_PORT |
| 드라이버 로그에 `speed_slider_mask is currently controlled by another RTDE client` | 펜던트 설치 탭에서 EtherNet/IP·PROFINET 비활성화 후 설치 저장. 드라이버는 몇 번 재시도하다가 종료되므로 그다음 `docker compose down && docker compose up -d`로 다시 시작 |
| 미러링이 멈춤, 화면에 `FROZEN` | 로봇이 재부팅되면(URCap 설치, 전원 재투입 등) 드라이버가 RTDE 재연결을 3번 시도하다 포기하고 마지막 값만 계속 보냄 → `docker compose restart driver bridge`. 브레이크가 잠긴 상태에서도 `FROZEN`으로 표시될 수 있음 |
| 펜던트 External Control 프로그램이 몇 초 만에 저절로 멈춤 (`Connection to reverse interface dropped`) | 로봇은 드라이버 명령을 `ROBOT_RECEIVE_TIMEOUT` 안에 못 받으면 프로그램을 끕니다. 드라이버 기본값 40 ms는 맥 Docker에는 짧아서 `.env`에서 0.2 s로 늘렸습니다(`ros/start_driver.sh`). 그래도 멈추면 0.3으로 올리고 `docker compose up -d` |
| `calibration parameters ... don't match` 오류 로그 | 동작에는 지장 없는 경고. 정밀한 TCP가 필요하면 나중에 `ur_calibration`으로 로봇 고유 캘리브레이션 추출 |
| 미러링 방향이 반대거나 어긋남 | `ur_type`이 `ur10`인지 (ur10e가 아님) |
