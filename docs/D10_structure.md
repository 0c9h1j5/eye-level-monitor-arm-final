# D10 구조 대응표 — 눈높이 자동 모니터암

10일차 · 작성 개발 · QA 검토 대기 · 상태 작성 · v1.4 · 2026-12-29

04 Development · 근거 [D06 시스템 구조](D06_architecture.md)(블록도·인터페이스 표), [D06-6 소프트웨어 구조서](D06-6_software.md#모듈-표)(함수 단위 모듈 표), [D09](D09_development.md), [D06-3](D06-3_mechanism.md), [D08](D08_risk.md), [D04](D04_tests.md) · 이 표대로 폴더를 만든다.

## ① 블록 → 층 → 폴더

| 블록 (D06·D06-6) | 층 | 저장소 자리 |
|---|---|---|
| 센서·인식 `read_person` | 감지 | `src/eye_level_arm/perception/perception.py` |
| 사람 상태 해석 `PostureMonitor`·`LeanDetector` | 감지 | `src/eye_level_arm/perception/posture.py` |
| 상태 기계 `Fsm`과 안전모드 S6·정전 하강·차단 | 판단 | `src/eye_level_arm/decision/fsm.py` |
| 목표 `screen_target` | 행동 | `src/eye_level_arm/control/target.py` |
| 역기구학 `solve` | 행동 | `src/eye_level_arm/control/ik.py` |
| 이동 `plan_move`·`time_profile`·`route_command`(실행 명령)·`alignment_error`·`interlock_waypoints` | 행동 | `src/eye_level_arm/control/motion.py` |
| 일체형 기동 점검 `ready` | 행동 | `src/eye_level_arm/control/install.py` |
| 간격·연결·전원·관절 범위·루프 감시 `gap_violation`·`link_alive`·`power_source`·`normal_goal`·`working_limits`·`interlock_ok`·`interlock_segment_ok`·`normal_route`·`j4_interlock_max_deg`·`LoopWatchdog` | 안전 | `src/eye_level_arm/safety/safety.py` |
| 복귀 순서 검사 `order_ok`·`select_order`(실시간 순서 판정 자료 미연결) | 안전 | `src/eye_level_arm/safety/return_route.py` |
| 고정 장면 표본 검사 [명세](spec/safety_scene_gap.md) · [점검](spec/safety_scene_gap_check.md) | 안전 | `src/eye_level_arm/safety/scene_gap.py` |
| 사용자 PC의 USB 생존 신호 수신 `PCLink` (보드 시각) | 연결 | `src/eye_level_arm/io/pc.py` |
| `show_popup` 모의 요청(목록에 저장, PC 창은 띄우지 않음) | 연결 | `src/eye_level_arm/io/notify.py` |
| 시뮬레이터 연결 (`mj_step`) | 연결 | `src/eye_level_arm/io/sim.py`(최소 장면 ArmSim, 정지 토크 모델), 통합 실행 `run.py` |
| 기록 `log_event`·`write_result` | 기록 | `src/eye_level_arm/logging/logger.py` |
| 판정 `judge_episode` | 기록 | `src/eye_level_arm/logging/judge.py` |
| 주고받는 값 `PersonState` 등 | 패키지 루트 | `src/eye_level_arm/interfaces.py` |
| 상태 기계 시작점 | 패키지 루트 | `src/eye_level_arm/run.py` |
| 설정값 읽는 곳 | 패키지 루트 | `src/eye_level_arm/config.py` |

메모:

- `posture.py`는 사람 상태(PersonState)를 `PostureEvents`로 바꾸는 10 Hz 해석이라 감지 층에 둔다. 행동을 부르지 않고, 제안할지는 상태 기계(`fsm`)가 정한다(D06-6 흐름도에서 인식 → 자세 판단 → 상태 기계 순서이고, 실행 위치 표에서도 인식과 같은 PC에서 10 Hz로 돈다).
- S0은 구동기 통신과 예비 전원, 휴식 멈춤 접촉을 점검한다. 정지와 하강 전이는 보드에서 실행할 논리다.
- `interfaces.py`는 어느 층에도 넣지 않는다. 층 폴더에 넣으면 층끼리 import가 생기기 때문이다.
- 실행기와 판단 층이 행동을 호출한다. 안전 층의 scene_gap.py는 예외로 MuJoCo를 직접 읽고 control.motion.trapezoid_state를 지연 가져온다. 반대로 control.motion은 표 밖 J1 회전 경로에서 scene_gap.yaw_path_clear를 부르고, 화면 앞쪽 여유 계산에는 safety.safety.front_margin_mm를 쓴다. 외접 상자 치수와 표본 간격은 이 모듈 내부에 둔다. 고정 장면과 기록 재생용이며 실시간 감시는 미연결이다.

## ② 다른 설계 문서 → 저장소 자리

| 설계 문서의 것 | 저장소 자리 |
|---|---|
| 기구 모델 (D06-3·D06-4) | 회귀 모델 `models/monitor_arm_v4.xml` 등 기존 그대로. 최종 외형 모델은 `models/final/`(STEP `monitor_arm.step`, 매개변수·관절 표, MJCF `monitor_arm.xml`·메시 `meshes/`·질량 근사 `mass_estimate.json`). 이전 형상 STEP과 MJCF는 `models/history/`(MJCF는 `models/history/v14_mjcf/`, `models/history/low_base_mjcf/`). 정전 복귀 전력 계산용 G-H1 관성 모델과 230경로 입력은 `models/gh1/`(검산 `scripts/check_return_paths.py`) |
| 장면 (D07) | 시험용 회귀 장면 `scenes/desk.xml` 등 기존 그대로. 최종 외형 확인용 장면 `scenes/desk_final.xml`. 직전 형상 장면은 `scenes/history/desk_v14.xml`, 받침을 높이기 전 장면은 `scenes/history/desk_low_base.xml` |
| 숫자: 주기 2 ms·인식 50걸음마다·PC 신호 0.4 s (D06) | `config/arm.toml` |
| 숫자: 6축 정상 범위와 쉬는 자세, 정전 복귀 예산, 6초 판정과 5초 이동 (D03·D06-3·D08, [최종 사양](final_spec.md)) | `config/arm.toml` |
| 숫자: 사람 간격 50 mm·물건 간격 40 mm·정지 1 s 안·일찍 감지 0.60 s·감지 지연 상한 0.1 s (D08) | `config/arm.toml` |
| 모듈 표 한 줄 ([D06-6 모듈 표](D06-6_software.md#모듈-표)·D09) | `docs/spec/<층>_<파일>.md`, 점검표는 `docs/spec/<층>_<파일>_check.md` |
| 상태 기계 시작점 | `src/eye_level_arm/run.py` |
| 시험 U·S·I·T (D04) | `tests/unit/`·`tests/fsm/`·`tests/integration/`·`tests/system/` |
| 그림·영상 | `docs/img/generated/<스크립트>/`, 손으로 만든 것은 `docs/img/manual/`, 영상은 `docs/media/generated/<스크립트>/`. 최종 외형 렌더는 `docs/img/final/portfolio/`, 장면 그림은 `docs/img/final/scene/`, 13일차 영상은 `docs/media/day13/`. 이전 렌더와 Fusion 캡처는 [교체 전 기록](img/history/before_day13/README.md)과 `docs/img/final_v14/`에 두었다. 서기 위치 변경 전 그림은 `docs/img/history/scene_042fda8/`. 최종 MJCF 확인 재현 스크립트는 `scripts/final/`, [현행 하강 계산](../logs/day13/descent.csv), 최종 높이 정지 자세·시야는 [measure.json](reference/final/measure.json), 이전 높이 결과는 [mujoco_results.json](reference/final/mujoco_results.json), 직전 형상 스크립트는 `scripts/history/final_v14/` |
| 번호 없는 참고 설명 | `docs/reference/` |

기존 장면의 J2 소프트 한계는 회귀용이다. 최종 외형 모델은 `working_limits`·`normal_goal`로 6축 정상 범위를 판정한다.

## 시험 파일 배정

아래 표는 `tests/`의 시험 파일 55개를 모았다.

이전 장면의 계산 회귀 시험은 최종 외형 모델의 성능 판정에 쓰지 않는다.

| 수준 | 파일 | 근거 |
|---|---|---|
| 단위 `unit/` | test_judge.py | U-16 `judge_episode` |
| 단위 `unit/` | test_loop_watchdog.py | U-24 `LoopWatchdog` |
| 단위 `unit/` | test_j2_soft_limit.py | 회귀 모델 J2 경계 |
| 단위 `unit/` | test_fk_dh.py | 회귀 모델 DH 정기구학 함수 |
| 단위 `unit/` | test_clamp.py | `check_clamp` 계산 함수 |
| 단위 `unit/` | test_gas_spring.py | `check_gas_spring` 계산 규칙 |
| 단위 `unit/` | test_power.py | 전원 선택, 보조전원 4S6P 후보 설정, 이상 방전량 산술, 최대 요구 10경로 단자전압 검산, 잘못된 입력 거부 |
| 단위 `unit/` | test_torque.py | `check_torque` 계산 함수 |
| 단위 `unit/` | test_heartbeat.py | USB 생존 신호 경계와 재연결 |
| 단위 `unit/` | test_motion.py | R-03 이동 시간, 최종 관절별 기구 범위 |
| 단위 `unit/` | test_interlock.py | J3 운전 상한과 큰 접힘 관절 연동, 길 판정, J4 먼저 내리는 경유점 |
| 단위 `unit/` | test_trapezoid.py | 사다리꼴 전환 시간, 관절 속도·가속 한도 |
| 단위 `unit/` | test_pose_routes.py | 자세 기준각의 거리·오차, 장면 서기 각, 쉬는 자세 → 기대기·후퇴·서기 경유점과 시간, 기준 진입 시각 |
| 단위 `unit/` | test_stop_decel.py | 정지 감속 150 ms, 간격 예측·근접 구역 정지 거리 |
| 단위 `unit/` | test_sensor_missing.py | 거리 센서 값이 없거나 이상하면 간격 위반 |
| 전이 `fsm/` | test_fsm_recline.py | 기대기 출발 순서, 정지와 재승인, 예비 용량 부족 시 거부 |
| 전이 `fsm/` | test_fsm_interlock.py | S3 이동 계획의 연동 위반 거부와 J4 먼저 내리는 길 승인 |
| 전이 `fsm/` | test_safety_counterexamples.py | 안전 논리 반례: 여섯 축, 출발각, 확인 의무, 정지 기한, 정지 입력 장치, 안착 신호 순서, 정전 막힘 대기, 고개 내밂, 센서 나이·고장 |
| 전이 `fsm/` | test_follow.py | 따라가기 켜기·끄기, 멀어지는 이동 즉시·다가감 1 s 유지 뒤 출발, 되돌아옴 정지, 선 뒤 보정, 후퇴 대안 |
| 전이 `fsm/` | test_sensor_missing_hold.py | 센서 값이 빠지면 S7 정지, 값이 돌아와도 재승인 전 대기 |
| 전이 `fsm/` | test_lean_warning.py | R-13·T-13 숙이기 경고 (자세 감지기 단위 시험도 함께 들어 있다) |
| 통합 `integration/` | test_scene_sensors.py | 장면·모델·센서를 이은 회귀 시험 |
| 통합 `integration/` | test_exterior_v4.py | 모델과 확인 코드 값을 이은 회귀 시험 |
| 통합 `integration/` | test_torque_paths.py | 경로와 토크를 이은 회귀 시험 |
| 통합 `integration/` | test_hold.py | 안전모드·정전·막힘·차단과 간격 예측 |
| 통합 `integration/` | test_return_paths.py | 정전 복귀 230경로 재시간화(가속 한도)와 보조전원 4S6P 전수 검산 |
| 통합 `integration/` | test_interlock_routes.py | 이전 230경로의 J3 상한과 연동만 검사. 현재 승인 수는 100개 |
| 통합 `integration/` | test_path_stop.py | 계획 경로 정지 토크 검사(최종 외형 질량 MuJoCo 모델), J3 운전 하한과 되돌림 |
| 통합 `integration/` | test_install.py | 기동 자기 점검과 첫 승인 |
| fsm/ | test_descent.py | 하강 전이 |
| fsm/ | test_fist.py | 주먹 고정 |
| fsm/ | test_fsm_invariants.py | 상태 불변 조건 |
| fsm/ | test_return_gate.py | 복귀 승인 |
| fsm/ | test_review2_counterexamples.py | 2차 검토 반례 |
| fsm/ | test_review3_counterexamples.py | 3차 검토 반례 |
| integration/ | test_demo_steps.py | 데모 단계 |
| integration/ | test_eval_gap.py | 평가 간격 |
| integration/ | test_final_scene.py | 최종 장면 |
| integration/ | test_power_loss_clearance.py | 정전 간격 |
| integration/ | test_scene_person.py | 장면 사람 |
| unit/ | test_ik.py | 역기구학 |
| unit/ | test_posture_monitor.py | 자세 변화 |
| unit/ | test_return_route.py | 복귀 순서 |
| unit/ | test_search_scripts.py | 탐색 스크립트 |
| unit/ | test_step_bodies.py | STEP 부품 |
| 단위 `unit/` | test_day13.py | 서기 기준선과 카메라 시야 |
| 단위 `unit/` | test_day13_review.py | 13일차 경로와 보정 검토 |
| 단위 `unit/` | test_recheck.py | 복귀 경로 재검사 |
| 통합 `integration/` | test_outage_refusal.py | 정전 하강 거부와 대기 시간 |
| 시스템 `system/` | test_run.py | T-33 대본 채점 R-01·02·03·11·12·14·15·18. R-25 전체는 미판정. [30판과 간격 재생](D12_eval.md) |
| 판단 `fsm/` | test_initial_fault.py | 정전·기동 첫 과부하 |
| 판단 `fsm/` | test_pulses.py | 단발 신호 순서와 기동·정전·정상 추종 |
| 통합 `integration/` | test_reserve_stop.py | 잔여 이동 감속과 다음 자세까지 재출발 금지 |
| 통합 `integration/` | test_leg_anchor.py | 키·자세에 따른 골반·무릎 연결 |
| 시스템 `system/` | test_sit_grid.py | 55곳 양방향 전환 |

## 폴더 트리

```
eye-level-monitor-arm/
├─ README.md
├─ CONTRIBUTING.md
├─ pyproject.toml
├─ uv.lock
├─ config/
│  ├─ arm.toml
│  ├─ return_samples.csv
│  ├─ return_recheck.csv
│  └─ return_decimal.csv
├─ models/
│  ├─ monitor_arm_v4.xml
│  ├─ monitor_arm_exterior_v4.xml
│  ├─ torque_exterior_v4.xml
│  ├─ monitor_arm_v1.xml
│  ├─ monitor_arm_v2.xml
│  ├─ monitor_arm_v3.xml
│  ├─ monitor_v3.xml
│  ├─ exterior_v4/
│  ├─ gh1/
│  │  ├─ gh1_power.xml
│  │  └─ return_routes.json
│  ├─ history/
│  │  ├─ README.md
│  │  ├─ monitor_arm_v14.step
│  │  └─ v14_mjcf/
│  └─ final/
│     ├─ README.md
│     ├─ monitor_arm.step
│     ├─ monitor_arm_params.md
│     ├─ monitor_arm_joints.txt
│     ├─ monitor_arm.xml
│     ├─ mass_estimate.json
│     └─ meshes/
├─ scenes/
│  ├─ desk.xml
│  ├─ desk_final.xml
│  ├─ desk_exterior_v4.xml
│  ├─ monitor.xml
│  ├─ arm/
│  └─ history/
├─ src/
│  └─ eye_level_arm/
│     ├─ __init__.py
│     ├─ interfaces.py
│     ├─ config.py
│     ├─ run.py
│     ├─ perception/
│     │  ├─ __init__.py
│     │  ├─ perception.py
│     │  └─ posture.py
│     ├─ decision/
│     │  ├─ __init__.py
│     │  └─ fsm.py
│     ├─ control/
│     │  ├─ __init__.py
│     │  ├─ target.py
│     │  ├─ ik.py
│     │  ├─ motion.py
│     │  └─ install.py
│     ├─ safety/
│     │  ├─ __init__.py
│     │  ├─ return_route.py
│     │  ├─ scene_gap.py
│     │  └─ safety.py
│     ├─ logging/
│     │  ├─ __init__.py
│     │  ├─ logger.py
│     │  └─ judge.py
│     └─ io/
│        ├─ __init__.py
│        ├─ notify.py
│        ├─ pc.py
│        └─ sim.py
├─ tests/
│  ├─ unit/
│  ├─ fsm/
│  ├─ integration/
│  ├─ system/
│  └─ data/
├─ docs/
│  ├─ README.md  dev_log.md  final_spec.md  cmf.md  days.md
│  ├─ D01~D13 문서와 D06-4_summary.html
│  ├─ demo/
│  ├─ spec/
│  ├─ reference/
│  ├─ img/
│  │  ├─ brand/
│  │  ├─ final/
│  │  ├─ final_v14/
│  │  ├─ generated/
│  │  ├─ history/
│  │  └─ manual/
│  └─ media/
│     ├─ day13/
│     ├─ final_v14/
│     └─ generated/
├─ scripts/
│  ├─ final/
│  └─ history/final_v14/
├─ blender/
├─ logs/
└─ results/
```

트리에서 자세한 파일 목록은 생략한 폴더가 있다(`models/exterior_v4/`·`models/final/meshes/`·`models/history/v14_mjcf/` 안의 메시·JSON, `scenes/history/`, `scenes/arm/`, `scripts/`·`blender/`의 파일, `docs/`의 D 문서 파일들, `docs/img/generated/` 아래 스크립트별 폴더의 그림들, `tests/` 수준 폴더 안의 시험 파일들). 폴더와 위에서 이름 든 파일은 실제 자리와 같다.

## 통합할 때 확인할 것

- 모의 반복 실행과 정지 피드백, PC 단절 하강을 연결했다. 실제 USB 통신과 정전 입력은 대본에 없다.
- 회귀 모델의 질량·센서와 최종 사양 값([final_spec.md](final_spec.md))은 별도로 관리한다. [장면 전환 범위](D07_scene.md)를 따른다.

## 변경 이력

- v1.4 (2026-12-29) 시험 파일 다섯 개를 표에 추가했다.

- v1.3 (2026-12-29) [공개 전 검수와 재시험](D13_checks.md)에 맞춰 장면 검사와 설정 파일을 등록했다.

- v1.2 (2026-12-29) 최종 외형 렌더와 장면 그림, 이전 캡처의 보관 위치를 구분했다.

- v1.1 (2026-12-29) 경로 명령·복귀 순서 함수와 모의 알림을 구분하고 13일차 시험 파일을 추가했다.

- v1.0 (2026-12-29) 구조 대응표에 D10을 부여하고 모듈·시험 파일 경로를 정리했다.
