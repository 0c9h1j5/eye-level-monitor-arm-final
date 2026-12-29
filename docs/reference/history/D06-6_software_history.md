# D06-6 소프트웨어 구조 — 눈높이 자동 모니터암

D06-6 · 소프트웨어 구조 · 작성 최현준 · 검토 최현준 · 상태 작성 · v1.16

9일차 산출물(교안 `software.md`). 개발 기준 D03 v1.24 · D06 v0.19 · D06-5 v1.18 · D06-3 v0.15([D09](D09_development_history.md)). `src/`의 틀은 이전 외형 4차 설계 기준(5.0 s·브레이크·9단계 설치·R-20)으로 만들었고 본문은 `raise NotImplementedError`다(`judge.py`, `motion.time_profile`, `fsm.py`의 기대기 출발 순서·숙이기 경고·잠금 전이, `posture.LeanDetector`, `safety.lock_state`·`LoopWatchdog`는 구현). **2026-12-16 확정 사양에 따른 코드 수정은 후속 구현 단계에서 진행한다.**

## 흐름

```mermaid
flowchart LR
  MJ["MuJoCo<br/>mj_step"] --> P["perception"]
  P --> PO["posture"]
  P --> F["fsm"]
  PO --> F
  MJ --> S["safety · 매 걸음"]
  S --> F
  I["install"] --> F
  F --> MO["motion"]
  MO --> T["target"]
  MO --> IK["ik"]
  MO --> S
  MO --> I
  MO -->|data.ctrl| MJ
  S -->|유지 명령| MJ
  F -->|문구, USB| N["notify · PC 팝업"]
  N -->|생존 신호, USB| S
  F --> L["logger"]
  L --> J["judge"]
```

한 걸음의 순서(D06): 안전 감시 → 정지 우선 적용 → 상태 기계 → 제어 → `mj_step`. 주기는 2 ms, 인식·자세 판단은 50걸음마다(10 Hz)다. 이 순서를 돌리는 `run.py`는 11일차에 만든다.

## 어디서 도는가 (2026-12-16 확정 반영, 상세 확인 필요)

| 위치 | 모듈 | 이유 |
|---|---|---|
| 팔 제어 보드 | fsm, motion(명령·관절 한계 소프트 조건), safety(정지·충돌·정전 내려앉기), install(자기 점검) | 내장 PC가 멈춰도 정지·모터 유지·정전 8초 내려앉기(R-19)·관절 힘 센서 충돌 정지가 동작해야 한다. 관절 한계 소프트 조건(`J2 < −60° → J3 ≥ 35°`, `J3 > 105° → J5 위 한계 하향`)도 여기서 검증·강제한다. 제어 루프 멈춤 감시(R-21)는 **축별 구동기 통신 끊김 반응(eRob CiA 402 vs RMD-X4/AK45 독자 CAN)과 독립 감시 회로 확인이 필요하다**(미설계, D08 H-24) |
| **받침 내장 PC** (필요 없으면 사용자 PC 프로그램) | perception(위 베젤 HDR+3D 깊이·받침 카메라 2대·아래 거리 센서 4개), posture, notify, logger, judge, target·ik·경로 계산 | 카메라 인식·경로 계획·알림. 내장 PC를 쓸 때 사용자 PC 연결 끊김은 팔 동작에 영향을 주지 않는다(R-17·R-18). 케이블은 관절·링크 내부로 숨긴다 |

시뮬레이션에서는 모두 한 프로세스에서 돌고, 판단 신호 끊김은 `link_ok` 입력으로 흉내 낸다.

## 모듈 표 (현행 `src/` 코드 기준 — 2026-12-16 확정 사양과 차이 표시)

> **문서·코드 차이(후속 갱신 대상):** 아래 표는 현재 저장소 `src/*.py`의 함수 목록이다. 2026-12-16 확정 사양과 어긋나는 부분은 다음과 같다: ① `judge.py`(5.0 s → 확정 4.0 s) ② `motion.py` `time_profile`(4.0 s 이동 → 확정 R-03 4.0 s 기준 이동 3.0 s) ③ `safety.brake_command`·`install.brake_holds`·`fsm.py` 브레이크 제어(브레이크 없음 확정 → 제거, 정전 8초 내려앉기 추가 필요) ④ `install.py` 무게 추정·나사 균형(일체형 출하 장착 → 자기 점검·예비 전원 점검으로 개편 필요) ⑤ `safety.lock_state`·`Observation.mount_lock`(R-20 보류/삭제 대상) ⑥ 관절 힘 센서 밀기·당기기·충돌 정지(R-22) 및 J2·J5 소프트 조건(J2 −74°~+10°·J3 ≥ 35°, J5 −100°~+11°·J3 > 105°) 함수 미구현.

| 모듈 | 파일 · 함수 | 입력 → 출력 | 단위 | 근거 |
|---|---|---|---|---|
| 인식 | `perception.py` · `read_person(model, data, inputs)` | 장면, 시험 입력(손바닥·버튼) → 사람 상태 | m, s | D06 인터페이스 ①② |
| 숙이기 | `posture.py` · `LeanDetector(seated).update(person, t)` | 등록한 앉기와 현재 어깨(m, 앞뒤 y와 높이 z), 시각(s) → `PostureEvents.shoulder_forward`(어깨 높이가 앉은 높이보다 `SEATED_Z_ABOVE`(150 mm, 제안값) 넘게 높지 않을 때만) | m, s | R-13 |
| 자세 판단 | `posture.py` · `PostureMonitor.__init__(reference)` | 기준 어깨·눈 → 객체 | m | D03 ②③ |
| 자세 판단 | `posture.py` · `PostureMonitor.update(person, t)` | 사람 상태, 시각 → 자세 변화·고개 내밂·자리 비움 | m, s | R-04, R-06, D06-5 |
| 자세 판단 | `posture.py` · `PostureMonitor.set_reference(person)` | 도착한 때의 사람 상태 → 기준 자세 교체, 억제 해제 | m | D06-5 TR-20 |
| 자세 판단 | `posture.py` · `PostureMonitor.suppress(person)` | 무응답·시간 초과 때의 어깨 → 30 mm 안에서는 다시 묻지 않음 | m | D06-5(같은 자세) |
| 목표 | `target.py` · `screen_target(eye, gaze, distance)` | 눈 위치, 시선 방향, 눈–화면 거리 → (화면 가운데 위치, 회전행렬 3×3) | m | R-01, R-02, R-14, D03 ② |
| 역기구학 | `ik.py` · `solve(model, data, position, rotation, q0)` | 화면 목표, 시작 관절각 → 관절각 6개 또는 해 없음 | m → rad | D06-3 |
| 이동 | `motion.py` · `plan_move(model, data, q_from, eye, gaze)` | 현재 관절각, 눈, 시선 → 목표 관절각과 결과(ok·해 없음·토크 초과·길 막힘) | m, rad | D06-5 TR-22·25, R-08, R-10 |
| 이동 | `motion.py` · `time_profile()` | 인자 없음 → (시각, 진행률). 4.0 s minimum jerk(2026-12-15: 벽이 없어 벽 감속은 없앰) | s | R-03, D06-5 |
| 이동 | `motion.py` · `joint_command(model, data, q_from, q_goal, t)` | 이동 시작·목표, 경과 시간 → data.ctrl(`time_profile`의 시간 계획 + 중력 보상 + 남은 오차 적분) | rad, s | R-03, D08-D09 기획안 5절 |
| 이동 | `motion.py` · `alignment_error(model, data, eye, gaze)` | 장면 상태 → (눈–화면 거리 m, 기준선 오차 mm, 화면 면 오차 deg) | m, mm, deg | R-01, R-02, R-14 |
| 설치·균형 | `install.py` · `estimate_mass(model, data, torque_estimate)` | 토크 추정 6개, 지금 자세 → 모니터 무게 추정(J4·J5) | N·m → kg | D06-5 S0, R-15·R-16 |
| 설치·균형 | `install.py` · `monitor_state(mass_kg, stable_s, threshold_kg, min_s)` | J4·J5로 추정한 무게, 지속 시간, 달림 기준 → none·reading·attached | kg, s | D06-5 TR-48·49, D08 H-19 |
| 설치·균형 | `install.py` · `install_limits(mass_kg, phase)` | 추정 무게, 설치 단계(none·attached) → 관절 6개 구동 상한(설계 토크 이하) | kg, N·m | D06-5 설치 순서, D08 H-18 |
| 설치·균형 | `install.py` · `install_pinch(limit_nm, torque_estimate, q_command, q_encoder, limit_rad)` | 설치 상한, 토크 추정, 명령·엔코더 → 상한에 붙은 채 밀린 관절 번호 | N·m, rad | D06-5 TR-50, D08 H-18 |
| 설치·균형 | `install.py` · `balance_advice(model, data, torque_estimate, mass_kg, tolerance)` | 토크 추정, 추정 무게 → J2·J3마다 ok·tighten·loosen, 무게 범위 밖이면 out_of_range | N·m | D06-5 TR-01~04, R-16 |
| 설치·균형 | `install.py` · `torque_within_limit(model, data, q, mass_kg)` | 관절각, 추정 무게 → 정적 토크가 6축 모두 한도 안인가 | rad, kg, N·m | D08 H-01 |
| 설치·균형 | `install.py` · `brake_holds(model, data, q_encoder_before, q_encoder_after, limit_rad)` | 걸린 뒤 모터 전류를 줄이기 전후 엔코더 → J2·J3 브레이크가 버티는가(확정) | rad | R-19, D08 H-16 |
| 안전 | `safety.py` · `clearances(model, data)` | 장면 상태 → 물건·책상, 사람 최단 거리 | m | R-08, R-10, D08 |
| 안전 | `safety.py` · `path_clearances(model, data, q_from, q_to)` | 길의 시작·끝 관절각 → 길 전체 최소 간격 | rad → m | D06-5 경로 표 |
| 안전 | `safety.py` · `gap_violation(clearance, previous, dt)` | 지금·직전 간격, 그 사이 시간 → 간격 − 다가가는 속도 × 0.60 s가 사람 50 mm 미만 | m, s | R-10, D06-5 |
| 안전 | `safety.py` · `encoder_fault(q_command, q_encoder, limit_rad)` | 명령 관절각, 엔코더 값, 임계(확인 필요) → 고장 | rad | D08 H-05 |
| 안전 | `safety.py` · `link_alive(last_heartbeat_s, t, timeout_s)` | PC 신호를 마지막으로 받은 시각 → 연결 정상인가 | s | R-18, D06-5 S6 |
| 안전 | `safety.py` · `lock_state(closed, last_valid_s, t, timeout_s)` | 잠금 접점 판독, 마지막 유효 판독 시각, 지금 → locked·unlocked·unknown(0.1 s 넘게 판독 없음이면 unknown). 구현·시험 있음 | s | R-20, D08 H-21 |
| 안전 | `safety.py` · `LoopWatchdog(timeout_s, pin_delay_s)` · `kick(t, stages)` · `poll(t)` · `driver_enable(t)` · `restart(t)` | 안전 감시·정지 적용·상태 기계·제어 네 단계가 순서대로 끝난 걸음만 먹이 → 0.05 s 넘게 없으면 걸려 핀 지연 0.01 s 뒤 드라이버 enable 차단, `restart` 전까지 유지. **시뮬레이션 논리 모델이고 하드웨어 watchdog·핀 보장이 아니다**(D08 H-24). 구현·시험 있음 | s | R-21 |
| 안전 | `safety.py` · `hold_command(model, data)` | 지금 자세 → 그 자세를 유지하는 data.ctrl(0으로 보내지 않음) | rad | R-11 |
| 안전 | `safety.py` · `brake_command(state, joint_speed, still_s, probe)` | 상태, 관절 속도, 속도 0 지속 시간, S0 탐침 요청 → J2·J3 풀기·걸기 2개(확정, J4·J5 브레이크 없음) | rad/s, s | R-19, D06-5 브레이크 |
| 상태 기계 | `fsm.py` · `Fsm.__init__()` | — → S0 설치·등록 상태 | — | D06-5 상태 |
| 상태 기계 | `fsm.py` · `Fsm.step(obs)` | 관측 → 상태 이름, 행동, 메시지와 PC 경고음 요청(`warning_sound`) | s | D06-5 전이표 TR-01~60, 우선순위 |
| PC 알림 | `notify.py` · `show_popup(kind, text)` | 종류(제안·알림·경고·설치), 문구 → 화면 팝업 | — | R-17, D06 ⑦⑩ |
| PC 알림 | `notify.py` · `heartbeat(t)` | 시각 → 팔에 보낼 생존 신호 | s | R-18, D06 ⑪ |
| 기록 | `logger.py` · `log_event(path, t, event)` | 시각, 이벤트 → JSON 한 줄 | s | D06-5(상태가 바뀔 때) |
| 기록 | `logger.py` · `write_result(path, row)` | 시험 값 → logs/results.csv 한 줄 | m, mm, s | R-07, D06 ⑧ |
| 판정(있음) | `judge.py` · `judge_episode(eye_screen_m, height_err_mm, settle_s, collisions, safety_stop, clearance_violation)` | 시험 값 → success·fail·safety_stop | m, mm, s | D03 ⑤ |

주고받는 형식(`PersonState`, `PostureEvents`, `Clearances`, `MovePlan`, `Observation`, `Command`)은 `src/eye_level_arm/interfaces.py`의 dataclass다. D06 v0.7 인터페이스 ①②⑩⑪과 같다.

## 누가 만드나

이름·입력·출력은 이 표(9일차), 시험은 구현 전에 사람이 확정, 함수 내용은 구현 담당(10일차), 검토는 최현준.

## 규칙

- 모듈끼리는 이 표와 `interfaces.py`의 값만 주고받는다.
- 단위는 m·rad·s·kg·N·m. 오차 값만 mm·deg(D03). 함수 이름에 단위를 붙이지 않고 docstring에 쓴다.
- 장면 파일은 `scenes/desk.xml` 하나다.
- 정지(S4·S7·S8·S9)는 `ctrl = 0`이 아니라 `safety.hold_command`다.
- 구현 담당은 시험 파일을 고치지 않는다.
- 확인 필요: 엔코더 오차 임계값(`limit_rad`)·지속 시간, 균형 허용 오차(`tolerance`). 값이 정해지기 전에는 임시값임을 코드에 적는다.

## 바뀐 기록

- v1.1: install을 부하 읽기·나사 안내로 바꾸고 notify·link_alive, 실행 위치 표를 더했다(2026-12-08).
- v1.2: `gap_violation`에 직전 간격·시간, `balance_advice`에 `left_stop`을 더했다. `link_alive`의 제한 시간은 0.8 s(R-18)다(2026-12-09).
- v1.3: `brake_command`·`brake_holds`를 더했다(브레이크 제안, 확정 전). 이 둘은 확정 전이라 시험 U-19·U-20도 제안이다.
- v1.4: 2026-12-09. `monitor_state`·`install_limits`·`install_pinch`를 더하고 `balance_advice`에서 `left_stop`을 뺐다(출고 최대 조임 철회). `brake_command`·`brake_holds`는 J2·J3 2개로 확정. `Observation`에 `monitor`·`pinched`, `Command`에 `torque_limit`을 더했다. 함수 28 → 31개.
- v1.6: 2026-12-11. `time_profile`을 더했다(함수 31 → 32개). 앞의 "4.0 s minimum jerk"에서 달라진 점: lean으로 가는 길 3개(sit·recline·stand → lean)는 같은 관절 직선 길을 벽 감속 시간 계획으로 간다(3.0\~3.97 s, 가속 0.83\~1.6 /s² 계단, jerk 제한 없음). **(2026-12-15 삭제: 벽이 없어 이 벽 감속 계획과 인자는 없앴다. D06-5)** `Fsm`에 S10 후퇴, `Observation.at_recline`, `Command.action="retreat"`를 더했다.
- v1.5: 2026-12-11. `gap_violation` 0.16 → 0.60 s, `link_alive` 제한 시간 0.8 → 0.4 s(위 v1.2 줄은 당시 값).
- v1.7: 2026-12-14 외형 4차 정렬. 웹캠을 카메라 2대로 고쳤다.
- v1.8: 2026-12-14 결정(벽 없는 책상). `time_profile`·`gap_violation` 설명을 옵션으로 고쳤다(v1.12에서 삭제).
- v1.9: 2026-12-14 승인(A안): 설치 9단계 개편에 맞춰 install 모듈의 설명 순서(장착 위치 이동 → 달림 감지 → 센서 인식 → 균형)를 D06-5 v1.11로 맞췄다. 함수 표·코드는 그대로(`install.py`는 빈 틀, 새 전이 TR-59·60도 코드 없음, `install.py` 머리말만 새 순서로).
- v1.10: D09 개발 기준을 반영하고 상태 기계가 따를 전이표에 TR-59·60을 포함했다.
- v1.11 (2026-12-15): 등록한 앉기 기준 판정과 경고음 요청 필드를 더했다.
- v1.12 (2026-12-15): 승인. R-09 삭제: `time_profile`에서 벽 간격 인자와 벽 감속을 없애 인자 없는 4.0 s minimum jerk로 줄였고(`src/eye_level_arm/control/motion.py`, 코드도 같이 바꿈), `clearances`·`gap_violation`·`Clearances`(`wall_m` 필드 삭제)에서 뒷벽을 뺐다.
- v1.13 (2026-12-15): 외부 검토 반영: 문서 간 불일치 정리. 확정한 요구·수치는 바꾸지 않았다. `plan_move` 결과에서 "거리 줄임"을 뺐고 `LeanDetector`에 앉은 높이 조건(`SEATED_Z_TOL`)을 적었다. 개발 기준 판을 현재 판으로 맞췄다.
- v1.14 (2026-12-15): `LeanDetector` 앉은 높이 조건을 `SEATED_Z_ABOVE`(앉은 높이 +150 mm 초과 제외, 아래쪽 제한 없음, 제안값)로 바꿨다.
- v1.15 (2026-12-15): 승인. `Observation.mount_lock`(locked·unlocked·unknown, 기본 locked는 기존 시험용), `Command.state`에 S11, `safety.lock_state`·`safety.LoopWatchdog`, `Fsm`의 TR-61~63을 더했다(구현·시험 있음).
- v1.16 (2026-12-16): 개발 기준 판을 D03 v1.24·D06 v0.19·D06-5 v1.18·D06-3 v0.15로 올리고, 실행 위치(받침 내장 PC 기본/PC 프로그램 선택, 브레이크 없음·정전 내려앉기·관절 한계 소프트 조건·힘 센서)와 현행 `src/` 코드와의 차이를 명시했다.
