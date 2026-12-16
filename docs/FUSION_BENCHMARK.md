# 3개 인식 모드 실측 절차

## 2026-12-14 Jetson 예비 측정

한 장면에서 각 모드를 순차 실행했다. 첫 ok까지 제외한 뒤 각 30개 상태 메시지를 집계했다. 모드 사이에 물체가 정지했는지 독립적으로 확인하지 못했다. 원본은 Jetson의 out/preflight-20261214-142245/ 안의 JSONL 및 report.json이다. out은 Git 추적에서 제외된다.

| 모드 | 처리 완료 | 후보가 하나 | 여러 후보 | 완료 표본의 촬영→수신 중앙값 | 단일 후보 XYZ 표준편차(mm) |
|---|---:|---:|---:|---:|---|
| C920 | 30 | 30 | 0 | 193 ms | 0.16 / 0.07 / 0.00 |
| D435i | 14 | 0 | 14 | 281 ms | 대상 미확정 |
| 융합 | 19 | 19 | 0 | 473 ms | 3.73 / 2.69 / 0.87 |

보정 검증을 통과한 표본은 없었다. 단일 후보 수는 정답 검출 수와 다르다. 웹캠은 마우스 높이를 40 mm로 고정하므로 Z 편차가 0이다. 융합의 X와 Y 표준편차는 이 장면에서 목표 2 mm보다 컸다. 웹캠과 융합의 평균 XY가 약 53 mm 달랐다. 정답이 없으므로 어느 쪽이 더 정확한지 판단할 수 없다. D435i는 여러 군집을 출력했다. 대상 이외의 물체를 치우거나 고정 구조물의 실측 영역을 exclude에 입력하고 모든 모드에서 같은 설정을 유지한다.

## 독립 측정 준비

1. 마커 0~3과 별개로 고정한 DICT_4X4_50 검증점의 중심을 base 좌표계에서 독립 계측한다. ros/fusion/setup.json의 checks에 ID 문자열과 [x,y,z] 미터 배열을 넣는다. 여러 지점 권장. 카메라 추정값을 정답으로 복사하지 않는다.
2. [센서 가이드](FUSION.md)에 따라 두 카메라 발행기만 실행한다. fusion 노드는 아래 스크립트가 순차 실행하고 종료한다. 같은 ROS 도메인에서 다른 fusion 노드를 동시에 실행하지 않는다. UDP와 로봇 제어는 사용하지 않는다.
3. 단일 물체를 ROI 안에 놓고 위치별 윗면 중심과 장축 방향을 독립 계측한다. 4행×5열로 가장자리와 중앙을 포함해 20곳을 권장한다. 원형 물체는 방향 평가에서 제외한다. CSV에서 XYZ는 m, yaw는 +X 기준 rad이며 π 주기다. 위치별로 실측한 행만 채워도 된다. 빈칸은 미측정이다.

## Jetson 실행

프로젝트 루트에서 실행한다. 첫 두 줄은 새 터미널마다 필요하다.

```bash
source /opt/ros/jazzy/setup.bash
source .venv-fusion/bin/activate
export OPENBLAS_NUM_THREADS=1
mkdir -p out
cp -n ros/fusion/truth.template.csv out/truth.csv

# 실측값 없이 상태와 반복성만 보는 예비 시험
python ros/fusion/experiment.py out/diagnostic --id trial -n 30
python ros/fusion/experiment.py out/diagnostic > out/diagnostic/report.json

# 실측 CSV 입력 후 P01에서 세 모드를 순서대로 30회씩 측정
python ros/fusion/experiment.py out/run01 --truth out/truth.csv --id P01 -n 30
python ros/fusion/experiment.py out/run01 > out/run01/report.json
```

세 모드가 모두 끝날 때까지 물체와 카메라를 고정한다. 물체를 옮기고 P02부터 P20까지 같은 폴더에서 반복한다. 기존 파일을 덮어쓰지 않으므로 재시험은 새 폴더에서 진행한다. Mac에서는 SSH로 Jetson 명령을 실행하거나 아래와 같이 보고서를 읽는다.

```bash
ssh cmcjetson@10.61.5.14 'cat ~/ur10_example/out/run01/report.json'
```

기본 준비 시간은 모드당 60초다. 준비 실패는 unmeasured로 표시하고 다음 모드로 넘어간다. 예열 중 로그는 원본에 남고 통계에서 빠진다. 준비 후에는 3초 동안 결과가 없으면 실패 1건으로 센다. 정답이 있으면 검증 통과한 단일 후보만 오차 계산에 사용한다. 클래스가 섞이거나 표본이 두 개 미만이면 위치별 오차를 생략한다. 단일 후보라도 다른 물체일 수 있으므로 원본과 대상 클래스를 확인한다.

mae, rmse, max, p95의 순서는 X, Y, Z, XY 거리, XYZ 거리이며 단위는 m다. matched_count는 동일 반복 횟수로 세 모드의 오차가 모두 계산된 위치 수다. mean_position_mae는 공통 위치를 동일 가중으로 평균한다. 위치 누락이나 낮은 성공률은 별도로 확인한다. 수신 지연은 end_to_end, CPU 및 GPU는 시스템 사용률, memory는 노드 RSS 바이트다.
