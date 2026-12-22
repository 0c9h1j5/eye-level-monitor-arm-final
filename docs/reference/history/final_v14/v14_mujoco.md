# 최종 외형 v14 — 렌더와 MuJoCo 확인 자료

> 기록: 최종 형상 이전(쉬는 자세 J4 −43°) 자료다. 최종 MJCF 확인 자료는 [mujoco.md](../../final/mujoco.md)에 있다.

이전 형상(v14)의 STEP([models/history/monitor_arm_v14.step](../../../../models/history/monitor_arm_v14.step))을 형상 변경 없이 메시로 바꿔 만든 렌더와 MuJoCo 확인 자료다. 사양·자세·관절 범위·정전 복귀 경로는 [최종 사양](../../../final_spec.md), [D06-3](../../../D06-3_mechanism.md), [D06-4](../../../D06-4_drive_sensor_bom_plan.md), `config/arm.toml`, `scenes/desk.xml`을 따른다. 결과 요약과 판정은 [D07 장면 구성표](../../../D07_scene.md#최종-외형-v14-mujoco-확인)에 있다. 모든 수치는 형상·운동학 계산이며 실측이 아니다.

## 파일 자리

| 자리 | 내용 |
|---|---|
| [docs/img/final_v14/renders/](../../../img/final_v14/renders/) | Cycles 렌더 11컷(4:3, 1600 × 1200). 발표용 16:9 원본은 저장소 밖 자료에 둔다 |
| [docs/img/final_v14/mujoco/](../../../img/final_v14/mujoco/) | MuJoCo 그림 (a)~(e)와 자세별 3/4 그림 12장 |
| [docs/media/final_v14/](../../../media/final_v14/) | 5초 이동(실제 속도), 정전 복귀(3배속) mp4·gif |
| [models/final/monitor_arm_v14.xml](../../../../models/history/v14_mjcf/monitor_arm_v14.xml) | v14 팔 MJCF. 메시 19개는 `models/final/meshes_v14/`(몸체별 관절 원점 기준, m), 질량 근사는 `models/final/mass_estimate_v14.json` |
| [scenes/desk_v14.xml](../../../../scenes/history/desk_v14.xml) | 회귀 장면 `scenes/desk.xml`의 책상·의자·물건·사람에 v14 팔을 넣은 장면. 키프레임 앉기·숙이기·기대기·서기·고개 내밂·쉬는 자세·작업 자세 |
| [v14_mujoco_results.json](v14_mujoco_results.json) | 자세별 관절각·눈–화면 거리·높이 오차·충돌, 72조합 충돌 표, 연동 조건 확인, 자세 전환 최소 시간, 5초 이동·정전 복귀 궤적 |
| [scripts/final_v14/](../../../../scripts/history/final_v14/) | 재현 스크립트(아래 "재현") |

## 렌더 목록

파일 이름은 `v14_<컷>_4x3.png`다.

| 컷 | 자세 | 내용 |
|---|---|---|
| `A_front34` | 기준(모든 관절 0°) | CMF 안 A 앞 3/4 |
| `A_back34` | 기준 | 안 A 뒤 3/4 |
| `A_side` | 기준 | 안 A 옆 |
| `A_rest34` | 쉬는 자세 J2 +20 · J3 +56.6 · J4 −43 | 안 A |
| `A_sit34` | 앉기 해 J2 −35 · J3 +47.8 · J4 −22.5 | 안 A |
| `A_stand34` | 서기에서 닿는 최선 J2 −16 · J3 −41.7 · J4 +48(높이 82.8 mm 부족) | 안 A |
| `A_closeup_J2`, `A_closeup_J3`, `A_closeup_wrist` | 기준 | J2·J3·손목 확대 |
| `B_front34`, `B_side` | 기준 | CMF 안 B |

안 A는 흰 무광 몸체, 하늘 #86CBEB 관절 캡·J5, 남색 #002B3B 받침·걸쇠다. 안 B는 하늘 링크, 흰 관절·받침·J5, 남색 캡이다. 주황 #FF8A1F는 화면 위 카메라 표시(`Monitor_Camera`)에만 썼다. 화면은 STEP의 `Monitor_Shell·Panel`(612 × 364 × 19 mm)이다. 책상은 1500 × 700 × 30 mm 가상 참나무 판이다.

## MuJoCo 그림·영상

| 파일 | 내용 |
|---|---|
| `a_pose_sheet.png` | (a) 대표 자세 시트: `scenes/desk.xml` 키프레임의 앉기·숙이기·기대기·서기·고개 내밂과 쉬는 자세 |
| `pose_<자세>_34.png` | 같은 자세의 3/4 그림(글자 없음) |
| `b_move_5s_strip.png`, `move_5s_rest_to_sit.*` | (b) 쉬는 자세 → 앉기 5.0 s 이동, 1 s 간격 연속 컷과 영상 |
| `c_power_loss_return.png`, `power_loss_return_x3.*` | (c) 정전 시 가장 긴 복귀 경로 26.18 s(기한 30 s). 영상은 3배속 |
| `d_top_view.png`, `d_top_view_close.png` | (d) 위에서 본 장면(앉기 자세) |
| `e_collision_check.png` | (e) 자기·책상 충돌 검사(72조합)와 관절 연동 조건 확인 |

## 방법과 가정

- 설치는 걸쇠 안쪽면이 책상 끝에 닿는 한 가지다(바깥면은 걸쇠 세로판이 상판과 겹쳐 성립하지 않아 결과 파일의 바깥면 값은 위치 민감도로만 본다). 화면 기준점은 패널 앞면 가운데, 눈 위치는 `scenes/desk.xml` 키프레임이다.
- 자세는 0.5° 격자에서 R-01(눈–화면 0.50~0.70 m)을 먼저 지키고 R-02 높이 오차(기대기는 32° 시선선에서 벗어난 거리)를 최소로 하는 후보 중 자기·책상 충돌이 없는 것을 골랐다(J1·J5·J6 = 0).
- 메시: STEP을 OpenCASCADE로 삼각형화했다(시뮬레이션·충돌 0.1 mm, 렌더 0.02 mm·0.05 rad). 형상은 바꾸지 않았다.
- 관절: 축·원점·범위는 v14 그대로이고 양의 각은 축에 대한 오른손 회전이다(J1 Z, J2·J3·J4 X, J5 Z, J6 Y). Fusion의 72조합 충돌 6건이 그대로 재현되어 축 방향을 확인했다.
- 충돌: MuJoCo 접촉(볼록 껍질 근사) 대신 STEP 삼각형 메시끼리 정밀 간섭 검사(FCL)를 썼다. 부품 7개 21쌍과 책상 판이다. 책상 위 물건과 사람은 검사하지 않았다.
- 그림·영상은 관절각 재생(운동학)이다. MJCF에는 위치 서보를 넣었지만 중력 보상이 없어 동역학으로 돌리면 J3·J4가 약 2.5° 처진다.
- 자세 전환 최소 시간은 [최종 사양 5절](../../../final_spec.md#5-구동)의 관절 속도·가속 한도 안에서 삼각 속도 프로파일로 필요한 시간이다.
- 정전 복귀 경로의 시작 각도와 구간 시간은 D06-4(계산 모델 G-H1) 값이다. v14 각도에서의 구간별 관절 배분과 끝 자세(v14 쉬는 자세, J1 유지)는 이 재현에서 정했다.
- 질량은 표시용 근사다. 몸체마다 2 mm 알루미늄 외피(2700 kg/m³) 질량을 구하고 화면을 뺀 몸체에 같은 배율(×2.83)을 곱해 전체를 11.067 kg(화면 2.5 kg 포함)에 맞췄다. 받침 3.50 · 기둥 0.69 · 긴 팔 1.92 · 짧은 팔 1.40 · 손목 0.74 · J5 0.31 · 화면 2.50 kg.

## 정전 복귀 전 범위 훑기

결과 파일의 `power_loss_return`은 D06-4의 최장 경로(계산 모델 G-H1의 시작 자세 230개 중 최장) 하나를 v14 형상에서 2026-12-22 이전 시간 배분(26.18 s, J6 가속 19.6 °/s²로 한도 초과)으로 재생한 것이다. `analysis.py`는 관절 속도·가속 한도를 지키는 배분으로 고쳤고(이 v14 각도 배분에서 24.46 s), 결과 파일과 그림은 다시 만들지 않았다. G-H1 230경로 재시간화 최장은 27.16 s다(D06-4). 같은 자료 묶음에서 복귀 순서를 재현 규칙으로 정해 관절 허용 범위 전체를 시작점으로 훑은 계산도 했다(결과 파일에는 넣지 않았다).

| 항목 | 값 |
|---|---|
| 재현 규칙 | J4 → −43°, J5·J6 → 0°, J2 → +20°·J3 → 54.73°를 차례로. 구간마다 10 °/s 사다리꼴(가속은 최종 사양 5절 한도), 받침 접근 1.87 s + 유지 1 s, J1 유지 |
| 시작 격자 | J2 4값 × J3 10° 간격 × J4 5값 × J5·J6 3값 중 시작·경로 충돌이 없는 4,141개 |
| 최장 | 46.2 s, 시작 (0, −35, −164.2, +48, −93, −92)°, 구간 10.66 + 9.99 + 22.67 s + 2.87 s |
| 문서 시작점 비교 | (−69.1, −35, 53, −13, 90, −92)°에서 재현 규칙 23.96 s, 문서 계산 26.18 s(구간 배분이 달라 절대값은 참고) |

전 범위 최장은 30 s 기한을 넘는다. 판단과 후속 과제는 [D08](../../../D08_risk.md#정전-복귀-시작-자세-조건)에 있다.

## 한계

- 계산 모델 G-H1과 Fusion v14의 각도 기준 대응, v14 쉬는 자세(J4 −43°)는 받침에 닿지 않았다(화면–J1 패드 약 155 mm). 쉬는 자세는 v14r에서 J4 0°·패드 면 접촉으로 바뀌었고, 이 자료의 그림·키프레임은 v14 그대로다. 정전 영상의 "안착"은 각도 도달로만 보인다.
- 토크·전류·보조전원 전압은 다시 계산하지 않았다(문서 값을 인용).
- 질량·관성은 근사다.
- 시험(`uv run pytest`)은 아직 회귀 장면 `scenes/desk.xml`을 쓴다. `scenes/desk_v14.xml`은 그림·확인용이며 시험에 연결하지 않았다.

## 재현

Python 3.12, `mujoco==4.2.0 cadquery-ocp==8.0.1.1.0 trimesh==5.2.6 python-fcl==0.7.0.11 numpy==2.5.5 pillow==13.0.0 imageio==2.39.0 imageio-ffmpeg==0.8.2 matplotlib==3.11.2`, Blender 5.3(Cycles)에서 만들었다. 저장소의 고정 환경(MuJoCo 4.1.0)에서도 `scenes/desk_v14.xml`이 열리는 것을 확인했다. 아래 명령은 `scripts/final_v14`에서 실행하고, 저장소 경로를 `<repo>`, v14 STEP을 `<step>`으로 둔다. `build_mjcf.py`는 팔·장면 MJCF를 한 폴더에 쓰므로, 저장소에는 메시 경로와 include 경로만 `scenes/` 기준으로 바꿔 넣었다. `mj_render.py`의 한글 글꼴은 `MJ_FONT` 환경 변수로 지정할 수 있다.

```sh
python step_to_meshes.py <step> raw_meshes 0.1            # 시뮬레이션·충돌용 메시(모델 좌표, mm)
python step_to_meshes.py <step> render_meshes 0.02 0.05   # 렌더용 메시
python analysis.py <repo> raw_meshes results_v14.json      # 자세·충돌·이동·정전 복귀 수치
python explore_move.py                                     # 자세 쌍 최소 이동 시간 탐색(저장소를 ./repo, 메시를 ./raw_meshes로 둔다)
python build_mjcf.py raw_meshes <repo> model               # MJCF·링크별 메시·질량 근사(results_v14.json을 model/.. 에서 읽음)
python mj_render.py model results_v14.json out             # MuJoCo 그림·영상
blender -b --python blender_render.py -- render_meshes results_v14.json bl_out 160
python post_renders.py bl_out renders                      # 투명 렌더를 배경에 합성
```
