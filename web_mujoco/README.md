# UR10 웹 시뮬레이터

UR10 CB3, OnRobot RG2, 프로파일 작업대를 브라우저에서 3D로 보고 조작합니다. 물리는 공식 MuJoCo WebAssembly 바인딩의 `mj_step`으로 계산하고, 화면은 Three.js(WebGL2)로 그립니다. 정적 파일만으로 동작하므로 Python 서버, ROS 2, Docker, SSH가 필요 없습니다. **실물 로봇에 연결하는 기능은 없습니다.**

**바로 실행: https://perman0519.github.io/ur10_example/** (WebGL2를 지원하는 PC나 휴대폰 브라우저, 첫 접속 때 약 7 MB 다운로드)

![Pick & Place](docs/pick.jpg)

| Joint | IK (막힌 목표) | 휴대폰 | 휴대폰, 패널을 내렸을 때 |
|---|---|---|---|
| ![Joint](docs/joint.jpg) | ![IK](docs/ik-blocked.jpg) | ![휴대폰](docs/phone.jpg) | ![패널을 내린 휴대폰](docs/phone-closed.jpg) |

## 실행

Node.js 22.12 이상이 필요합니다.

```bash
cd web_mujoco
npm ci
npm run dev        # http://127.0.0.1:5173
npm run build      # dist/ 에 정적 사이트 생성
npm run preview    # 빌드 결과 확인
npm test           # 단위 테스트와 native C++ 비교 (Node, 약 6초)
npx playwright install chromium   # 처음 한 번
npm run test:e2e   # 빌드 결과를 /ur10_example/ 하위 경로에 띄워 브라우저로 시험
SITE_URL=https://perman0519.github.io/ur10_example/ npm run test:e2e   # 배포된 사이트를 시험
SOFTWARE_GL=1 CI=1 npm run test:e2e   # GPU 없는 CI와 같은 소프트웨어 렌더링으로 시험
```

`npm run dev`, `build`, `test`는 먼저 `scripts/pack-assets.mjs`를 실행합니다. 이 스크립트는 `../models`의 MJCF와 메시를 주석을 뺀 뒤 `public/generated/models.bin`(gzip, 4.3 MB) 하나로 묶습니다. 브라우저는 이 파일을 풀어 메시를 WASM 가상 파일시스템에 씁니다.

## 모드

| 모드 | 할 수 있는 일 |
|---|---|
| Pick & Place | 물체와 상자를 3D 화면이나 패널에서 고르면 접근 → 하강 → 파지 → 상승 → 이동 → 놓기 → 복귀를 실행합니다. |
| Joint | 관절 6개와 RG2 폭을 슬라이더나 숫자로 조절합니다. 관절은 ghost로 미리 보고 **실행**을 눌러야 움직입니다. RG2 폭은 바로 적용됩니다. |
| IK | 3D 핸들을 끌거나 XYZ/RPY를 입력합니다. 도달할 수 없거나 관절 제한을 넘거나 충돌하는 목표는 이유를 표시하고 실행을 막습니다. |

- **일시정지**는 물리를 그 순간 멈추고, **중지**는 검사한 경로 위에서 0.25초 동안 감속해 멈춥니다. **Reset**은 즉시 처음 상태로 돌립니다.
- 데모가 도는 동안 수동 조작은 잠깁니다.
- TCP는 기존 C++ 프로그램과 같이 **닫힌 손끝**(플랜지에서 231.2 mm)입니다. 그리퍼를 열면 손끝은 최대 55 mm 위로 올라갑니다.
- 좌표는 로봇 베이스 기준입니다. 회전은 `Rz(Yaw)·Ry(Pitch)·Rx(Roll)`입니다.

### 단축키

각 버튼에 키가 표시됩니다(터치 화면과 좁은 창에서는 숨김). 한글 입력 상태에서도 동작하고, 숫자 칸에 입력하는 동안에는 `Esc`만 동작합니다.

| 키 | 동작 | 키 | 동작 |
|---|---|---|---|
| `Space` | 일시정지 / 재개 | `1` `2` `3` | Pick & Place / Joint / IK |
| `Esc` | 중지 | `Q` `W` `E` | 빨간 큐브 / 노란 원기둥 / 보라 블록 |
| `Enter` | 실행 (Joint, IK) | `A` `S` | 초록 상자 / 파란 상자 |
| `H` | Home | `G` `T` | 이동 핸들 / 회전 핸들 (IK) |
| `0` | Reset | `L` | 한국어 / English |
| `R` | 시점 초기화 | `Z` `X` `C` | 탑뷰 / 정면 / 옆면 |

`Tab`으로 버튼을 옮겨 다니는 동안에는 `Space`와 `Enter`가 선택된 버튼을 누릅니다.

정면은 물체와 상자가 놓인 쪽(-X)에서, 옆면은 거기서 90° 돌아간 -Y 쪽에서 로봇을 봅니다. 탑뷰는 정면에서 본 방향 그대로 위에서 내려다봅니다.

### 언어와 휴대폰

- 브라우저 언어가 한국어면 한국어, 아니면 영어로 시작합니다. 화면 위의 버튼으로 바꾸면 그 브라우저에 기억됩니다.
- 휴대폰에서는 패널 위쪽 손잡이나 탭 줄을 아래로 밀면 패널이 접히고 3D 화면이 넓어집니다. 안내 문구와 일시정지·중지·Home·Reset은 남습니다. 접은 상태에서도 물체와 상자를 3D 화면에서 골라 옮길 수 있습니다.

### 파지는 실제 접촉으로 합니다

물체는 질량과 관성이 있는 자유 강체이고, 손가락 고무 패드와의 마찰만으로 들립니다. 위치를 덮어쓰거나 용접하는 코드는 없습니다. 이송 중 양쪽 패드가 물체에 닿아 있는지 계속 확인하고, 놓치면 멈춘 뒤 `파지 실패`를 표시합니다. 성공 메시지도 물체가 실제로 상자 안에 있을 때만 나옵니다. 따라서 별도의 kinematic 데모 모드는 만들지 않았습니다.

## 구조

| 위치 | 역할 |
|---|---|
| `mjcf/cell.xml` | 웹 전용 장면: 상자, 동적 물체, 접촉 설정 |
| `src/sim/scene.ts` | `ur10_cb3.xml`, `rg2.xml`, `profile_table.xml`을 `mjSpec`으로 결합. 물리용과 계획용 모델 생성 |
| `src/sim/simulation.ts` | 2 ms 고정 timestep `mj_step`, 궤적 추종, 접촉 판정 |
| `src/planning/` | 충돌 검사, 수치 IK, 보간, 경로 계획 |
| `src/robot/arm-ik.ts`, `wasm/` | `mac/cpp/src/arm_ik.cpp`를 그대로 컴파일한 WASM |
| `src/view/`, `src/app/` | Three.js 화면, 상태 관리, 패널, 단축키, 한국어·영어 문구(`text.ts`) |

물리는 `setInterval`에서 실제 시간만큼 고정 timestep으로 진행하고, 화면은 `requestAnimationFrame`에서 `geom_xpos`, `geom_xmat`을 읽기만 합니다.

### 기존 장면과 다른 점

`ur10_control_scene.xml`은 로봇 두 대를 겹쳐 놓은 표시용 장면이고 actuator gain이 0이라 물리 시뮬레이션에 쓸 수 없습니다. 웹 장면은 로봇이 한 대이고 다음을 추가했습니다.

- 관절마다 위치 서보. 토크 한계는 330/330/150/56/56/56 Nm이고 로봇 자중은 보상합니다.
- RG2 한 축을 최대 3.3 Nm(손끝에서 약 35 N)로 구동. 나머지 다섯 관절은 기존 equality 제약으로 따라갑니다.
- 메시에 없는 고무 패드(한쪽 4.6 mm)를 접촉용 상자로 추가
- 충돌 여유 3 cm는 계획용 모델에만 적용. 물리 모델의 margin은 0입니다.

### C++ 코드 재사용

| C++ | 웹 | 이유 |
|---|---|---|
| `arm_ik.cpp` | **수정 없이 WASM으로 컴파일** (22 KB) | Eigen만 사용 |
| `controller.cpp`의 IK, 충돌 검사, 보간 | TypeScript 포팅 | 공식 `@mujoco/mujoco`는 `mj_*` C 심볼을 export하지 않고 메모리도 분리돼 있어 별도로 컴파일한 C++을 링크할 수 없음 |
| `pick_plan.cpp`, `into_box.cpp` | 속도 프로파일, 수직 이동, 후보 자세 선택을 포팅. 상자 안 자리 찾기는 새로 작성 | 위와 같음 |

`wasm/arm_ik.wasm`은 저장소에 들어 있어 Emscripten 없이 빌드됩니다. `arm_ik.cpp`를 고치면 `npm run build:wasm`으로 다시 만드세요(Emscripten 4.0.10에서 확인). 다시 만들지 않으면 해시 테스트가 실패합니다.

### 재생 경로와 충돌 검사

재생과 충돌 검사는 `src/planning/spline.ts`의 같은 3차 Hermite 함수를 씁니다. 0.4초 간격의 점 사이를 관절 변화 2° 이하 간격으로 검사하는 방식은 C++ `interpolate`와 같습니다. 직선 경로가 막히면 베이스 먼저, 팔 먼저, 위로 8 cm, 16 cm 순서로 우회를 시도하고, 모두 막히면 실행하지 않습니다.

## 검증 결과 (2026-12-22)

환경: M1 Pro, macOS, Chromium 161, MuJoCo 4.0.1. 단위 테스트 30개와 브라우저 테스트 19개가 통과했습니다. 브라우저 테스트는 로컬 빌드, 소프트웨어 렌더링, GitHub Actions(Ubuntu, GPU 없음), 배포된 사이트에서 각각 실행했습니다. Safari, Firefox, 실제 휴대폰에서는 시험하지 않았습니다(휴대폰 화면은 Chromium의 Pixel 7 에뮬레이션).

### native C++과 비교

기준값은 `reference/native_reference.cpp`가 기존 C++ 코드를 직접 호출해 만듭니다(`npm run reference`, 방 벽은 제외).

| 항목 | 표본 | 최대 차이 |
|---|---|---|
| FK 위치 / 회전 | 60 자세 | 5.0e-16 m / 7.8e-16 |
| 해석적 IK (`armPoses`) | 60 목표, 해 378개 | 2.4e-14 rad |
| 수치 IK (`solve`) | 도달 50개 | 5.7e-15 rad |
| 수치 IK, 도달 불가 | 10개 | 양쪽 모두 실패로 판정 |
| 경로 보간 | 388 점 | 4.4e-16 rad |
| 자세 허용/거부와 사유 | 400 자세 (허용 246) | 불일치 0 |

### 시뮬레이션

| 항목 | 결과 |
|---|---|
| Pick & Place (물체 3 × 상자 2) | 6/6 성공, 2초 뒤에도 상자 안에서 1 mm 이내 유지 |
| 한 상자에 세 개를 넣고 하나를 다시 옮기기 | 성공 |
| 이송 중 미끄러짐 | 0.8 mm 이하 |
| 놓은 위치 오차 (수평) | 0.5 mm 이하 |
| 궤적 추종 오차 | 약 0.1° |
| 패드 마찰을 없앤 대조 시험 | 놓친 것을 감지하고 실패로 표시 |
| IK 목표 도달 (시뮬레이션된 TCP) | 0.5 mm 이내 |
| 화면 | 60 FPS, 실시간 1.00배속 (GPU 없는 소프트웨어 렌더링은 약 5 FPS) |

## GitHub Pages

https://perman0519.github.io/ur10_example/ 에 배포돼 있습니다. 정적 파일만 올리고, 계산은 모두 접속한 사람의 브라우저에서 합니다. Vite `base`가 상대 경로(`./`)라 fork한 저장소의 하위 경로에서도 그대로 동작합니다.

`.github/workflows/web-mujoco-pages.yml`이 시험과 배포를 자동으로 합니다.

| 언제 | 하는 일 |
|---|---|
| Pull Request를 만들거나 새로 push할 때 | 단위 테스트, 빌드, 브라우저 테스트. 배포하지 않음 |
| `main`에 합칠 때 | 같은 시험을 하고 모두 통과하면 배포 |
| Actions → web-mujoco-pages → Run workflow | `main`이면 시험 후 배포, 다른 브랜치면 시험만 |

`web_mujoco/`(문서 제외), `models/`, `mac/cpp/**/arm_ik.*`, 워크플로 파일이 바뀐 경우에만 실행됩니다. 전체 약 3분 걸리고, 시험이 하나라도 실패하면 이전에 배포한 사이트가 그대로 유지됩니다. `mac/`, `linux/`, `ros2_ws/`의 기존 프로그램은 시험하지 않습니다.

fork한 저장소에서는 먼저 Settings → Pages → Source를 **GitHub Actions**로 바꿔야 합니다.

## 알려진 제한

- `into_box.cpp`의 **물체를 세워 좁은 상자에 넣기**는 없습니다. 웹 데모는 위에서 잡아 낮은 상자에 내려놓습니다. 이 동작은 기존 `mujoco_control --into-box`로 미리 볼 수 있습니다.
- 카메라 인식, 손동작 제어, 실물 로봇 미러링은 없습니다. 기존 `mac/`, `linux/` 프로그램을 쓰세요.
- 파지하는 약 2초 사이에 중지하면 손끝이 물체나 작업대에 너무 가까워 Home이 거부될 수 있습니다. Joint 모드에서 RG2를 연 뒤 Home을 누르거나 Reset을 누르세요.
- 기울어진 물체는 잡지 않습니다. 물체가 넘어지거나 떨어지면 Reset을 누르세요.
- 우회 경로는 위의 네 가지뿐입니다. 갈 수 있는 길이 있어도 거부할 수 있습니다.
- `workspace.xml`의 방 벽은 넣지 않았습니다. **웹에서 통과한 경로가 실제 작업 공간에서 안전하다는 뜻이 아닙니다.**
- 작업대 상판은 모델 값(z = -6.5 mm, 수평)입니다. 실측 기울기는 반영하지 않았습니다.
- 서보 gain, 마찰, 물체 질량은 시뮬레이션용으로 정한 값이며 실물에서 측정하지 않았습니다.
- 브라우저 탭을 가리면 타이머가 느려져 시뮬레이션도 느려집니다.
- Chromium에서만 시험했습니다. Safari, Firefox, 실제 휴대폰은 확인하지 않았습니다. 휴대폰 화면은 Chromium의 기기 에뮬레이션 결과입니다.
- `ur10_cb3.xml`에 들어 있는 이 로봇의 공장 보정값은 빌드에도 포함됩니다. 이미 이 공개 저장소에 있는 값입니다.

## 라이선스

빌드 결과의 `generated/licenses.txt`에 전문이 들어가고, 화면의 "오픈소스 라이선스"에서 열 수 있습니다.

| 대상 | 라이선스 |
|---|---|
| UR10 메시 (Universal_Robots_ROS2_Description) | BSD-3-Clause |
| RG2 메시 (tonydle/OnRobot_ROS2_Description) | MIT |
| MuJoCo, `@mujoco/mujoco` | Apache-2.0 |
| three.js | MIT |
| Eigen (`arm_ik.wasm`에 포함) | MPL-2.0 |

작업대 메시는 이 저장소의 `tools/make_profile_table.py`가 만든 것입니다. 이 저장소 자체에는 아직 라이선스 파일이 없습니다. 참고한 [rebot-b601-pingpong](https://github.com/Welt-liu/rebot-b601-pingpong)(Apache-2.0)에서는 코드, 디자인, 애셋을 가져오지 않았습니다.
