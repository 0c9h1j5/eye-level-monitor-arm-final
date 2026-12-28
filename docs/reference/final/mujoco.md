# 최종 외형 — MuJoCo 확인 자료

> 장면과 MJCF는 최종 높이(J2 축 Z 239 mm − 책상 상면 Z 5.5 mm = 책상 위 233.5 mm) STEP([models/final/monitor_arm.step](../../../models/final/monitor_arm.step))에서 다시 만들었다. 아래 결과 요약과 `mujoco_results.json`은 아직 받침을 높이기 전(J2 축 174 mm) 값이다. 최종 높이에서 다시 잰 세 자세와 시야는 [D07](../../D07_scene.md#최종-외형-mujoco-확인)에 있다.

최종 외형 모델 STEP([models/final/monitor_arm.step](../../../models/final/monitor_arm.step))을 형상 변경 없이 메시로 바꿔 MuJoCo 장면에 넣고 자세·충돌·이동 시간·정전 복귀 경로를 확인한 자료다. 결과 요약과 판정은 [D07 장면 구성표](../../D07_scene.md#최종-외형-mujoco-확인)에 있다. 모든 수치는 형상·운동학 계산이며 실측이 아니다. [세 자세](../../img/final/scene/pose_sheet.png)와 [시야](../../img/final/scene/fov_sheet.png)는 새 앉기·서기 위치를 반영했다. 이전 형상(쉬는 자세 J4 −43°)의 이동 그림과 영상은 이력으로 구분한다. 직전 형상 자료는 [기록](../history/final_v14/v14_mujoco.md)에 있다.

## 파일 자리

| 자리 | 내용 |
|---|---|
| [models/final/monitor_arm.xml](../../../models/final/monitor_arm.xml) | 최종 외형 MJCF. 메시 29개는 `models/final/meshes/`(몸체별 관절 원점 기준, m), 질량 근사는 `models/final/mass_estimate.json` |
| [scenes/desk_final.xml](../../../scenes/desk_final.xml) | 회귀 장면 `scenes/desk.xml`의 책상·의자·물건·사람에 최종 팔을 넣은 장면. 서기 인체는 Y −141.91 mm, Z +0.03 mm, 앉기 계열 인체와 의자는 Y −94.94 mm, Z −1.35 mm 이동했다. 키프레임 앉기·숙이기·기대기·서기·고개 내밂·쉬는 자세(J4 0°)·작업 자세 |
| [measure.json](measure.json) | 최종 높이 정지 자세 7건과 센서 시야. 저장소 루트에서 추가 의존성을 임시로 불러와 재현한다. `uv run --with python-fcl --with trimesh python scripts/final/measure_scene.py /tmp/measure.json /tmp/measure.csv` |
| [mujoco_results.json](mujoco_results.json) | 이전 높이의 자세별 관절각·눈–화면 거리·높이 오차·충돌, 72조합 충돌 표, 연동 경계, 자세 전환 최소 시간, 5초 이동, 정전 복귀 230경로(`power_loss_return.all_routes`), 230경로 밖 시작 자세 훑기(`power_loss_return_sweep`), J4 전 구간 틈(`interlock_j4_scan`), J3 운전 상한 +56.6° 재계산(`j3_soft_limit_56_6`) |
| [scripts/final/](../../../scripts/final/) | 재현 스크립트(아래 "재현") |

## 결과 요약 (걸쇠 안쪽면 설치)

| 항목 | 값 |
|---|---|
| 쉬는 자세 (0, 20, 56.6, 0, 0, 0) | 화면 아랫면–받침 패드 0.10 mm 면 접촉, 화면–책상 95.1 mm. 화면 앞면은 책상 쪽(아래)을 향하고 뒷면이 위로 간다 |
| 앉기 · 기대기 · 서기 높이 오차 | 25.3 · 0.0 · 82.8 mm(서기 불합격), 자기·책상 충돌 없음 |
| 72조합 자기 / 책상 충돌 | 6 / 18 |
| 연동 경계, 기구 상한 J3 +58.5°(J5 0°) | J2 +20°에서 J4 ≤ −5.5°(그때 화면–패드 1.05 mm, 화면–받침 3.27 mm). 더 내리면 화면–받침 틈이 J4 −6.5°에서 1.29 mm까지 좁아진다. J2 −35°에서 J4 ≤ +5.5°. 이전 설계안 J4 −4°(J2 +20°)는 받침 패드와 닿는다 |
| 연동 경계, 운전 상한 J3 +56.6°(J5 0°) — **확정 규칙의 근거** | J2 +20 · +10 · 0 · −10 · −20 · −35°에서 J4 ≤ 0 · +4 · +6 · +7 · +8 · +8°. J2 +20°에서 J4 −43~0° 모두 간섭 없음, 최소 틈 화면–패드 0.10 mm(쉬는 자세 면 접촉), 화면–기둥 5.55 mm, 화면–받침 6.54 mm(J4 −3.5°). J4 +48°는 \|J5\| ≥ 88° 또는 J3 ≤ +41.1°. 72조합 자기 6·책상 18건과 대표 자세·230경로(J3 최대 53°)는 그대로 |
| 쉬기 → 앉기 5초 이동 | J4 이동 22.5°, 최고 9.0 °/s, 경로 충돌 없음 |
| 자세 전환 최소 시간 | 쉬기 → 앉기 5.00, 앉기 → 기대기 7.31, 앉기 → 서기 8.81, 기대기 → 서기 4.05, 서기 → 쉬기 6.14, 기대기 → 쉬기 5.52 s |
| 정전 복귀 230경로 | 14.27~27.83 s, 30 s 초과 0, 0.1 s 간격 STEP 메시 검사에서 230경로 모두 자기·책상 충돌 없음, 최장 경로 화면–책상 최소 79.3 mm. 사람 거리는 이 검사에서 제외했다. [최종 높이 STEP의 별도 계산](power_loss/README.md)에서 사람 간격을 지키는 순서가 있는 출발 자세는 230개 중 218개다(최장 29.86 s) |
| 230경로 밖 시작 자세 훑기(참고) | 최장 36.04 s(시작 0, −35, −164.2, −43, −93, −92°), 30 s 초과 |

## 방법과 가정

- 메시: STEP을 OpenCASCADE로 삼각형화했다(시뮬레이션·충돌 0.1 mm). 형상은 바꾸지 않았다.
- 자세: 0.5° 격자에서 R-01(눈–화면 0.50~0.70 m)을 먼저 지키고 R-02 높이 오차(기대기는 32° 시선선에서 벗어난 거리)를 최소로 하는 후보 중 자기·책상 충돌이 없는 것을 골랐다(J1·J5·J6 = 0). 눈 위치는 `scenes/desk.xml` 키프레임이다.
- 충돌: MuJoCo 접촉 대신 STEP 삼각형 메시끼리 정밀 간섭 검사(FCL)를 썼다. 부품 7개 21쌍과 책상 판(1500 × 700 × 30 mm)이다. 책상 위 물건과 사람은 검사하지 않았다.
- 정전 복귀 230경로: [check_return_paths.py](../../../scripts/check_return_paths.py)의 시간 배분(관절별 가속 한도, 받침 접근 J3 1.87°를 1°/s·2°/s², 유지 1 s)과 [return_routes.json](../../../models/gh1/return_routes.json)의 시작 각도(G-H1)를 이 모델 각도에 그대로 적용했다.
- 연동 경계: J2 표본 6개(+20·+10·0·−10·−20·−35°)마다 J3를 상한에 두고 J5·J6 0°에서 J4를 +48°부터 0.5° 간격으로 내려 자기 충돌이 없어지는 첫 값을 찾았다. J4 +48° 쪽은 J5와 J3를 0.5° 간격으로 바꿔 찾았다. 기구 상한(+58.5°)과 운전 상한(+56.6°) 두 경우를 계산했다. `interlock_j4_scan`은 J2 +20°에서 J4 −43~+48°를 0.5° 간격으로 훑어 화면과 패드·기둥(패드 제외)·받침·긴 팔·책상 최소 거리를 적은 표다.
- 확정 규칙과 구현: J3 운전 상한 +56.6°, J3 > +41.1°에서 J4 ≤ 위 표(표본 사이 J2는 양 끝 중 작은 값). 설정은 `config/arm.toml`의 `joint.j3_operating_max_deg`·`[interlock]`, 판정은 `src/eye_level_arm/safety/safety.py`, J4를 먼저 내리는 경유점은 `src/eye_level_arm/control/motion.py`다([D06-3](../../D06-3_mechanism.md#자유도와-관절)).
- 230경로 밖 시작 자세 훑기: 시작 → J5·J6 0° → 쉬는 자세 직전(J3 −1.87°) → 받침 접근의 재현 규칙이다. 속도 10 °/s와 관절별 가속 한도는 230경로와 같고, G-H1 들어 올림 경유점은 없다. 시작 격자는 J2 4값 × J3 10° 간격 × J4 5값 × J5·J6 3값이고, 시작·경로 충돌 없는 4,141개를 훑었다. 230경로 밖의 시작 자세이고 계산 방식이 달라 참고값이다.
- 질량: 이전 형상의 2 mm 알루미늄 외피 근사(전체 11.067 kg, 화면 2.5 kg)에 바뀐 외피 면적만 더했다(합 약 11.07 kg). 실측이 아니다.
- 그림·영상은 관절각 재생(운동학)이다. MJCF에는 위치 서보를 넣었지만 중력 보상이 없어 동역학으로 돌리면 처진다.

## 재현

Python 3.12, `mujoco cadquery-ocp trimesh python-fcl numpy pillow imageio imageio-ffmpeg matplotlib`, Blender(Cycles)에서 만들었다. 저장소의 고정 환경(MuJoCo 4.1.0)에서 `scenes/desk_final.xml`이 열리는 것을 확인했다. 아래 명령은 `scripts/final`에서 실행하고, 저장소 경로를 `<repo>`, STEP을 `<step>`으로 둔다. `build_mjcf.py`는 저장소 배치 그대로(`models/final/`, `scenes/desk_final.xml`) 쓴다. `mj_render.py`의 한글 글꼴은 `MJ_FONT` 환경 변수로 지정할 수 있다.

```sh
python step_to_meshes.py <step> raw_meshes 0.1            # 시뮬레이션·충돌용 메시(모델 좌표, mm)
python analysis.py <repo> raw_meshes results.json          # 자세·충돌·연동 경계(기구 상한)·이동 시간
ARM_VARIANT=final_j3_operating python analysis.py <repo> raw_meshes results_j3_operating.json   # 운전 상한 +56.6° 기준 연동 경계
python interlock_scan.py raw_meshes interlock_j4_scan.json   # J2 +20°에서 J4 전 구간 틈
python return_paths.py <repo> raw_meshes results.json      # 정전 복귀 230경로 충돌 검사와 230경로 밖 훑기
python build_mjcf.py raw_meshes <repo>                      # 최종 높이 MJCF·메시·질량 근사·장면
python measure_scene.py measure.json measure.csv            # 세 자세·간격·센서 시야 측정
python scene_figures.py measure.json images                 # 세 자세·시야·카메라 그림
python mj_render.py <repo> results.json out                # MuJoCo 그림·영상
```

## 서기 위치 변경 후 하강

[다섯 자세와 전환 중 100점](descent.md)에서 이전 O4 하강의 물건 간격 미달은 19건이었다. 경유점을 바꾼 뒤 하강 105건과 평상 이동 20개에서 기준 미달은 없었다. [이전 정지 측정](../history/measure_042fda8.json)과 구분한다.
