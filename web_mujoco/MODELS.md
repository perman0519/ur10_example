# 모바일 양팔 로봇: 3D 모델의 출처와 라이선스

모바일 양팔 페이지(`mobile.html`)에 쓰는 모델을 **공식 자료에서 온 것**과 **공개 사양과 사진을 보고 새로 만든 근사 모델**로 나눠 적습니다. 웹 페이지의 "오픈소스 라이선스" 링크에서 라이선스 전문을 볼 수 있습니다.

## 공식 자료에서 온 모델

| 부품 | 원본 | 라이선스 | 사용한 것 |
|---|---|---|---|
| AMR MiR250 | [DFKI-NI/mir_robot](https://github.com/DFKI-NI/mir_robot) `0f32785`, `mir_description` | BSD-3-Clause ([LICENSE](../models/assets/mir250/LICENSE)) | 차체, 캐스터, 스캐너 메시와 바퀴 위치 |
| UR7e 2대 | [UniversalRobots/Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) `d2d53bb`, `config/ur7e` | BSD-3-Clause ([LICENSE](../models/assets/ur7e/LICENSE)) | 기구학 치수, 관절 한계, 질량과 관성, `config/ur7e`가 지정한 링크 메시(`meshes/ur5e`) |
| CB5.6 OEM DC 컨트롤러 2대 | Universal Robots의 STEP 파일 `1005703_A.step` | [Terms and Conditions for Use of Graphical Documentation](../models/assets/cb5/TERMS.txt) | 외형 메시 |
| RG2 2대 | [tonydle/OnRobot_ROS2_Description](https://github.com/tonydle/OnRobot_ROS2_Description) | MIT ([LICENSE](../models/assets/rg2/LICENSE)) | 기존 고정형 시뮬레이터의 모델 그대로 |
| 손목 D435 2대, 머리 D435i | [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) `realsense_d435i` | Apache-2.0 ([전문](licenses/realsense.txt)) | 기존 고정형 시뮬레이터의 모델 그대로. 두 기종은 겉모양이 같아 같은 메시를 씁니다. |

UR 컨트롤러 메시에는 다음 문구가 따라갑니다. *© 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of Graphical Documentation.*

원본 메시는 [tools/convert_mobile_meshes.py](../tools/convert_mobile_meshes.py)로 줄였습니다. 겉면이 원본에서 벗어나는 한계는 MiR250 차체 0.4 mm, 캐스터와 스캐너 0.8 mm, 컨트롤러 0.5 mm입니다. 28 MB인 STEP 원본은 저장소에 넣지 않았습니다.

공식 자료와 다르게 한 점은 다음과 같습니다.

- MiR250의 바퀴, 램프, 파란 표시등은 원본 메시에 없거나 한 덩어리로 붙어 있어 기본 도형으로 만들었습니다. 구동 바퀴 2개와 캐스터 4개는 각각 따로 돕니다.
- MiR250의 질량 94 kg은 제품 사양 값입니다. 질량 중심과 관성은 공개된 값이 없어 URDF의 위치와 상자 모양 가정에서 계산했습니다.
- 바퀴는 바닥에 닿는 부분만 구(球)입니다. 원기둥으로 두면 MuJoCo가 선 접촉으로 계산해 제자리 회전이 막힙니다.
- UR7e는 공칭 치수를 씁니다. 특정 로봇의 보정값이 아닙니다.
- 컨트롤러는 케이스 기준 크기가 451×168×150 mm입니다. STEP 원본에는 커넥터와 고정 부품이 붙어 있어 바깥 치수가 492×199×196 mm이고, 전장함 공간도 이 값으로 잡았습니다. 질량은 4.3 kg입니다.

## 근사 모델

공식 CAD를 찾지 못했거나 이 프로젝트에만 있는 부품입니다. 참조 이미지와 공개 사양에 맞춰 [scripts/mobile-parts.mjs](scripts/mobile-parts.mjs)가 입체 메시를 만들고, 치수는 [mjcf/mobile.json](mjcf/mobile.json)에 있습니다. **질량과 치수는 가정한 값이며 실물 설계도가 아닙니다.**

| 부품 | 크기 (mm) | 질량 |
|---|---|---|
| 통합 전장함: 통풍구, 서비스 도어, 비상정지 버튼, 상태 표시등 포함 | 760 × 540 × 215 | 18 kg |
| 배터리 | 270 × 240 × 170 | 14 kg |
| DC 전원 장치 | 240 × 200 × 90 | 3 kg |
| 중앙 프레임: 리브, 양쪽 팔 장착판, 볼트, 케이블 호스 포함 | 팔 장착 높이 820 | 22 kg |
| 머리 카메라 기둥과 브래킷 | 카메라 높이 1080 | 1.2 kg |
| 손목 카메라 브래킷 | 기존 손목 카메라 위치에 맞춤 | 무시 |
| 랙 받침, 상자 받침, 공장 바닥과 주변 설비 | 장면에 맞춤 | 고정 |

AMR 위에 실린 무게는 팔과 그리퍼를 포함해 약 112 kg으로, MiR250의 최대 적재량 250 kg보다 가볍습니다. 로봇 전체는 약 206 kg입니다.

## 기존 시뮬레이터에서 그대로 가져온 것

원형판(지름 310 mm, 두께 12 mm, 3.5 kg), 링(바깥지름 360 mm, 안지름 280 mm, 두께 12 mm, 1 kg), 칸막이 상자는 고정형 시뮬레이터의 형상 코드와 치수(`mjcf/parts.json`)를 그대로 씁니다. 같은 상자를 왼쪽과 오른쪽에 하나씩 놓고, 판이 앉는 높이를 맞추려고 바닥에 폼을 더했습니다(원형판 상자 60 mm, 링 상자 10 mm). 부품 랙도 같은 코드로 만들고 크기와 꽂는 개수, 간격(60 mm)만 바꿨습니다.

## 다시 만들기

```bash
python3 -I tools/convert_mobile_meshes.py ur7e   <Universal_Robots_ROS2_Description> models/assets/ur7e
python3 -I tools/convert_mobile_meshes.py mir250 <mir_robot>                         models/assets/mir250
python3 -I tools/convert_mobile_meshes.py cb5    <1005703_A.step>                    models/assets/cb5
cd web_mujoco && npm run assets
```
