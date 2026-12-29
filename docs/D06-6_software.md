# D06-6 소프트웨어 구조

D06-6 · 소프트웨어 구조 · 9일차 · 작성 최현준(개발) · 검토 담당 QA(대기) · 상태 작성 · v2.9 · 2026-12-29

## 한 걸음의 순서

시뮬레이션 한 걸음은 2 ms다. 자세 인식은 50걸음마다, 보드의 안전 감시는 매 걸음 실행하는 설계다. 통합 실행(`run.py`)도 상태 기계를 매 걸음(2 ms), 사람 상태를 10 Hz로 돌린다. 다만 별도 워치독 루프는 없고 상태 기계 안에서 판단한다. USB를 통한 PC 입력이 멈춰도 보드의 시간은 계속 흐른다.

| 층 | 입력과 출력 | 실행 위치 |
|---|---|---|
| io | USB 수신 시각, 카메라·센서·전원 상태를 관측으로 바꾼다. | PC·보드 경계 |
| perception | 눈과 양쪽 어깨로 자세를 읽는다. 통합 실행기는 손바닥과 정지를 별도로 넣는다. 주먹은 판단 시험에서 직접 넣는다. | 사용자 PC |
| safety | 생존 신호 경과 시간·간격·충돌·전원 이상을 감시한다. | 제어 보드 |
| decision | 제안·승인과 주먹 고정, 새 손바닥에 따른 재개를 판단한다. 보드는 정지·하강·차단을 우선 적용한다. | PC 판단과 보드 비상 전이를 시뮬레이션에서 함께 표현 |
| control | 정상 목표의 경로와 휴식 자세 명령을 구분한다. | PC 계획·보드 구동 |
| logging | 모든 층의 사건과 시험 결과를 기록한다. | 사용자 PC |

[interfaces.py](../src/eye_level_arm/interfaces.py)의 Observation과 Command가 판단의 입출력이다. [구조 대응표](D10_structure.md)에서 각 모듈의 위치를 확인할 수 있다. 실제 USB 통신 규약, PC가 꺼졌을 때 보드의 경고 출력 수단과 구동기 통신은 미확인이다.

[시스템 구조](D06_architecture.md)의 감지·안전 입력을 최소 장면에서는 대본으로 대신한다. 카메라 두 대와 거리 센서 두 개는 설계 단계다.

```mermaid
flowchart LR
 A["대본의 눈·어깨"] --> R["read_person"] -->|"PersonState 10 Hz"| O["Observation"]
 R --> M1["PostureMonitor"] -->|"PostureEvents"| O
 B["손바닥·정지·연결 입력"] --> O
 O -->|"2 ms"| F["Fsm.step"]
 F -->|"Command"| P["plan_move·plan_route·plan_descent"]
 P -->|"MovePlan"| O
 P -->|"경유점 rad·시간 s"| C["route_command"]
 C -->|"6축 rad"| M["ArmSim"]
 M -->|"각도 rad·정지 여부"| O
 F -->|"사건"| L["JSONL·CSV"]
 M -->|"추적값"| L
```

## 모듈 표

함수 단위 표다. 주요 인자는 [코드](../src/eye_level_arm/) 순서로 적고 기본값은 생략했다. 입력·출력·단위·근거는 [모듈 명세](spec/_template.md)(`docs/spec/<층>_<파일>.md`)를 따른다. 시험 칸에서 직접 호출과 통합 실행을 통한 간접 확인을 구분한다. 검증하지 않은 함수는 시험 없음으로 적는다. **미구현**은 함수 틀(이름·설명)만 있고 `NotImplementedError`를 내는 것이다.

| 층 | 파일 | 함수·자료형 | 입력(단위) | 출력(단위) | 상태 | 시험 | 명세 |
|---|---|---|---|---|---|---|---|
| 감지 | perception/perception.py | `read_person(model, data, inputs)` | MuJoCo 모델·상태, 모의 입력(시각·눈·시선·어깨·손바닥·확인). 쉬는 자세의 받침 앞 카메라 입력은 아직 없음 | `PersonState`(m) | 구현(대본 입력) | test_run.py 간접 | [U-01](spec/perception_perception.md) |
| 감지 | perception/posture.py | `PostureMonitor.__init__(reference)`·`update(person, t)`·`set_reference(person)`·`suppress(person)` | 사람 상태(m), 시각(s) | `PostureEvents`(자세 변화·고개 내밂·자리 비움·숙이기) | 구현 | test_posture_monitor.py | [perception_posture](spec/perception_posture.md) |
| 감지 | perception/posture.py | `LeanDetector.__init__(seated)`·`update(person, t)` | 앉기 사람 상태(m), 사람 상태(m), 시각(s) | 숙이기 여부(bool) | 구현 | test_lean_warning.py | [perception_posture](spec/perception_posture.md) |
| 판단 | decision/fsm.py | `Fsm.step(obs)` | `Observation`(손바닥·주먹은 `person.palm_new`·`person.fist_new`) | `Command`(상태·행동·문구·전원·기한 s·휴식 목표 °) | 구현 | test_fsm_recline.py, test_fsm_interlock.py, test_lean_warning.py, test_hold.py, test_install.py, [test_fist.py](../tests/fsm/test_fist.py) | [decision_fsm](spec/decision_fsm.md) |
| 행동 | control/target.py | `screen_target(eye, gaze, distance)` | 눈 위치(m), 시선 단위벡터, 눈–화면 거리(m) | 화면 가운데(m), 회전행렬 3×3 | 구현 | test_ik.py | [control_target](spec/control_target.md) |
| 행동 | control/ik.py | `solve(position, rotation, q0, bounds_deg)` | 화면 목표(m)·회전행렬, 시작 관절각 6개(rad), 관절 범위(°) | 관절각 6개(rad) 또는 None | 구현(옆면 사슬, 위치 2 mm) | test_ik.py | [control_ik](spec/control_ik.md) |
| 행동 | control/motion.py | `time_profile(duration_s)` | 이동 시간(s) | 시각(s)·진행률 배열 | 구현 | test_motion.py | [control_motion](spec/control_motion.md) |
| 행동 | control/motion.py | `interlock_waypoints(q_from, q_goal, segment_ok)` | 출발·목표 관절각(rad), 구간 판정 함수 | 지날 자세들(rad, 마지막이 목표) 또는 None | 구현 | test_interlock.py, test_fsm_interlock.py | [control_motion](spec/control_motion.md) |
| 행동 | control/motion.py | `plan_move(q_from, eye, gaze, segment_ok, ratio_fn, distances)` | 출발 관절각(rad), 눈 위치(m), 시선 단위벡터, 구간 판정·정지 토크 비율 함수, 후보 거리(m) | `MovePlan` | 구현(plan_route로 구간·정지 토크 검사) | test_demo_steps.py·test_pose_routes.py | [control_motion](spec/control_motion.md) |
| 행동 | control/motion.py | `plan_route(q_from, points, segment_ok, ratio_fn, scale, result_goal)` | 출발·경유·결과 각(rad), 구간 검사·토크 비율 함수, 속도 배율 | MovePlan(구간 시간 s) | 구현 | test_pose_routes.py·test_descent.py | [명세](spec/control_motion.md) |
| 행동 | control/motion.py | plan_descent(q_from, rest, segment_ok, ratio_fn) | 출발·쉬기 각(rad), 구간·감속 검사 | 출발각별 계획 또는 거부 이유 | 구현, 표 밖 J1 회전은 고정 장면 검사, 실시간 사람 감시 미연결 | test_descent.py | [명세](spec/control_motion.md) |
| 행동 | control/motion.py | `route_command(q_from, points, durations, t, descent=False)` | 출발·경유 각(rad), 구간 시간·경과(s) | 6축 명령(rad) | 구현 | test_pose_routes.py·test_descent.py, test_run.py 간접 | [명세](spec/control_motion.md) |
| 안전 | safety/return_route.py | `order_ok(c)`·`select_order(evaluate, sequence)` | ReturnCheck(m·s·건수), 평가 함수와 순서 목록 | bool, 순서명 또는 None | 구현, 통합 판정 자료 미연결 | test_return_route.py | [명세](spec/safety_return_route.md) |
| 행동 | control/motion.py | `joint_command(q_from, q_goal, t)` | 출발·목표 관절각(rad), 경과 시간(s) | 관절 명령(rad) | 구현(route_command와 같은 사다리꼴) | 직접 시험 없음 | [control_motion](spec/control_motion.md) |
| 행동 | control/motion.py | `alignment_error(screen_center, screen_normal, eye, gaze)` | 화면 가운데(m)·법선, 눈 위치(m)·시선 | 거리(m), 기준선 오차(mm), 화면 면 오차(°) | 구현 | test_run.py | [control_motion](spec/control_motion.md) |
| 행동 | control/install.py | `ready(checks)` | `SelfCheck` 또는 None | 기동 허용(bool) | 구현 | test_install.py | [control_install](spec/control_install.md) |
| 안전 | safety/safety.py | `link_alive(last_heartbeat_s, t, timeout_s)` | 마지막 수신 시각(s), 현재 시각(s), 기한(s) | 연결(bool) | 구현 | test_heartbeat.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `power_source(external, reserve)` | 외장·보조 전원(bool) | "external"·"reserve"·"none" | 구현 | test_power.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `gap_violation(clearance, previous, dt)` | 지금·이전 간격(m), 걸음(s) | 위반(bool) | 구현 | test_hold.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `working_limits(j2_deg, j3_deg, j5_deg)` | J2·J3·J5(°) | 기구 범위 안(bool) | 구현 | test_motion.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `normal_goal(q_rad)` | 관절각 6개(rad) | 기구 범위·J3 운전 범위·연동 안(bool) | 구현 | test_fsm_recline.py, test_interlock.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `j4_interlock_max_deg(j2_deg)` | J2(°) | 큰 접힘 구간 J4 상한(°) | 구현 | test_interlock.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `interlock_ok(q_rad)` | 관절각 6개(rad) | 연동 지킴(bool) | 구현 | test_interlock.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `interlock_segment_ok(q_from, q_to)` | 출발·도착 관절각(rad) | 직선 전체가 범위·연동 안(bool) | 구현 | test_interlock.py, test_interlock_routes.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `normal_route(q_from, points)` | 출발 관절각, 지날 자세들(rad) | 길 전체가 범위·연동 안(bool) | 구현 | test_interlock.py, test_fsm_interlock.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `LoopWatchdog.kick(t, stages_done)`·`poll(t)`·`hold_requested(t)`·`restart(t)` | 시각(s), 이번 걸음에 끝낸 단계 | 정지·유지 요청(bool) | 구현 | test_loop_watchdog.py | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `clearances(model, data)` | MuJoCo 모델·상태 | `Clearances`(m) | 미구현 | 없음 | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `path_clearances(model, data, q_from, q_to)` | MuJoCo 모델·상태, 출발·도착 관절각(rad) | 길 전체 최소 `Clearances`(m) | 미구현 | 없음 | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `encoder_fault(q_command, q_encoder, limit_rad)` | 명령·엔코더 관절각(rad), 임계(rad, 미정) | 고장(bool) | 미구현 | 없음(상태 기계 시험은 `Observation.encoder_fault` 입력값으로 봄) | [safety_safety](spec/safety_safety.md) |
| 안전 | safety/safety.py | `j2_within_soft_limit(q_goal)` | 관절각(rad) | 회귀 모델 J2 소프트 한계 안(bool) | 구현(회귀 모델 전용) | test_j2_soft_limit.py | 없음 |
| 기록 | logging/judge.py | `judge_episode(eye_screen_m, height_err_mm, settle_s, collisions, safety_stop, clearance_violation)` | 거리(m), 오차(mm), 시간(s), 충돌 수, 안전 중단·간격 위반(bool) | "success"·"fail"·"safety_stop" | 구현 | test_judge.py | [logging_judge](spec/logging_judge.md) |
| 기록 | logging/logger.py | `log_event(path, t, event)`·`write_result(path, row)` | 파일 경로, 시각(s), 사건·결과(dict) | JSON 한 줄, CSV 한 줄 | 구현 | test_run.py | [logging_logger](spec/logging_logger.md) |
| 연결 | io/pc.py | `PCLink.receive(t)` | 보드 수신 시각(s) | 없음(`last_heartbeat_s`에 저장) | 구현 | test_heartbeat.py | [io_pc](spec/io_pc.md) |
| 연결 | io/notify.py | `show_popup(kind, text)`·`heartbeat(t, stop_input_ok)` | 알림 종류·문구, 시각(s), 정지 입력 정상(bool) | 팝업 요청, 생존 신호 | 구현(통합 실행용, 실제 PC 화면 없음) | test_run.py | [io_notify](spec/io_notify.md) |
| 연결 | io/sim.py | `ArmSim`·`StopTorqueModel` | 관절 명령(rad), 관절각·속도 | 최소 장면 한 걸음, 정지 토크 비율 | 구현(메시 없는 최소 장면) | test_run.py, test_path_stop.py | [T-33·32](spec/io_sim.md) |
| 루트 | interfaces.py | `PersonState`·`PostureEvents`·`Clearances`·`MovePlan`·`SelfCheck`·`Observation`·`Command`·`ReturnCheck`(자세별 최소 거리 m, 충돌·연동 위반 표본 수, 시간 s) | 층 사이 자료(m, s, rad) | — | 구현 | test_hold.py, test_install.py, test_fsm_interlock.py | [root_interfaces](spec/root_interfaces.md) |
| 루트 | config.py | `load_config(path)` | 설정 파일 경로 또는 생략 | 설정 사전 | 구현 | test_power.py | [root_config](spec/root_config.md) |
| 루트 | run.py | `main()`·`run(out_dir, script=None, return_check=None, *, seed=0, logs=None, height_cm=None)`·`score(trace, sc, out, *, fixed_drop=None)` | 키(cm, 생략 시 기본 장면), 출력 폴더, 대본, 복귀 판정 함수. 채점에는 추적 표본·시나리오·출력 경로 | 채점 행과 실행 기록 | 구현(대본 실행) | test_run.py | [root_run](spec/root_run.md) |
| 안전 | safety/scene_gap.py | scene·nearest·align_legs·yaw_path_clear | 자세와 키 비율 | 장면·표본 거리·경로 통과 여부 | MuJoCo와 행동 층 보간 직접 사용 | test_leg_anchor.py | [명세](spec/safety_scene_gap.md) |

[모의 입력 점검](spec/perception_perception_check.md)과 [최소 장면·정지 토크 점검](spec/io_sim_check.md)은 직접 시험과 간접 확인을 구분한다. 안전 층의 간격 계산 두 함수와 엔코더 이상 판정은 미구현이다.

## 변경 이력

- v2.9 (2026-12-29) [공개 전 검수와 재시험](D13_checks.md)에 맞춰 실행 인자와 장면 검사 의존을 명시했다.

- v2.8 (2026-12-29) 모의 입력과 장면 점검표를 분리하고 경로 명령의 실제 시험을 연결했다.

- v2.7 (2026-12-29) 자세 사건 흐름과 모의 입력·최소 장면 명세를 연결했다.

- v2.6 (2026-12-29) 주먹 고정과 새 손바닥으로 재개하는 판단 시험을 대본 입력과 구분했다.
- v2.5 (2026-12-28) 쉬기 전환 변경과 하강 재검사 결과를 반영했다.
- v2.4 (2026-12-28) 하강 함수와 시험 반영.
- v2.3 (2026-12-28) [1~9일차 개정 내용](reference/history/revision_20261228.md) 반영.

- v2.2 (2026-12-22) 공개 전 재검수 반영: 모듈 표 현황(구현된 계획·명령·기록·실행), 통합 실행의 실행 주기.
- v2.1 (2026-12-22) 함수 단위 모듈 표를 넣었다. 이름·인자는 코드, 입력·출력·단위는 모듈 명세, 시험은 시험 파일과 대조했다.
- v2.0 (2026-12-22) 문서 정리: 작업 판 이름과 값의 변천을 본문에서 빼고 최종 값과 [최종 사양 기준표](final_spec.md) 링크로 맞췄다.

<details>
<summary>정리 전 판 (v1.0~v1.17)</summary>

- v1.17 (2026-12-17) 받침 내장 PC와 정전 하강을 전제로 한 소프트웨어 구조를 이전 판과 구분했다.
- v1.16 (2026-12-16) 받침 내장 PC와 정전 하강 등 새 설계와 구현의 차이를 적었다.
- v1.15 (2026-12-15) 장착 잠금과 제어 감시를 넣고 전이를 60 → 63개로 늘렸다.
- v1.14 (2026-12-15) 숙이기 범위를 앉은 높이 ±100 mm → 위로 150 mm 이내로 바꾸고 하한을 없앴다.
- v1.13 (2026-12-15) 이동 결과에서 거리 줄임을 빼고 숙이기 판정에 앉은 높이를 넣었다.
- v1.12 (2026-12-15) 뒷벽 감시를 빼고 이동 시간을 4초로 통일했다.
- v1.11 (2026-12-15) 등록한 앉기 높이와 경고음 요청을 전달하도록 했다.
- v1.10 (2026-12-15) 상태 기계의 기준 전이를 58 → 60개로 늘렸다.
- v1.9 (2026-12-14) 설치 10단계 → 9단계 개편에 맞춰 장착 위치 이동과 체결 확인 순서를 고쳤다.
- v1.8 (2026-12-14) 벽이 있는 설치에서만 벽 간격을 보도록 했다.
- v1.7 (2026-12-14) 외형 4차에 맞춰 웹캠 1대 → 카메라 2대로 바꾸고 감속 계획을 고쳤다.
- v1.6 (2026-12-11) 벽 근처 감속을 계획하는 함수를 추가해 함수가 31 → 32개로 늘고 숙이기로 가는 세 경로의 이동 시간이 4.0초 → 3.0~3.97초로 줄었다.
- v1.5 (2026-12-11) 감지 여유를 0.16 → 0.60초, 단절 판정을 0.8 → 0.4초로 바꿨다.
- v1.4 (2026-12-09) 브레이크를 J2·J3에 한정하고 장착 감시를 더해 함수를 28 → 31개로 늘렸다.
- v1.3 (2026-12-09) 브레이크 명령과 유지 여부를 검사하는 함수를 제안했다.
- v1.2 (2026-12-09) 간격 변화와 조임 상태를 읽고 0.8초 동안 생존 신호가 없으면 단절로 보도록 했다.
- v1.1 (2026-12-08) 설치 안내를 부하 읽기와 나사 조절로 바꾸고 알림·연결 감시를 넣었다.
- v1.0 (2026-12-07) 소프트웨어 모듈별 책임과 함수 입출력을 정리했다.

</details>

- 이전 판과 바뀐 기록은 [기록](reference/history/D06-6_software_history.md)에 있다.
