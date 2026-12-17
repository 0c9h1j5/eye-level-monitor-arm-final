# 코드 명세 — safety/safety.py

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D08, D06-5, D06-6 모듈 표, D04 U-10~U-13·U-17·U-19·U-23~U-25

감시 함수 대부분은 아직 빈 틀이다. `j2_within_soft_limit`·`lock_state`·`LoopWatchdog`는 구현돼 있다. 이 명세에서 자세히 보는 것은 `encoder_fault`(D09 모듈 표)다.

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| `clearances(model, data)` | 장면 상태 | 물건·책상, 사람 최단 거리(m) | R-08, R-10, D08 |
| `path_clearances(model, data, q_from, q_to)` | 길의 시작·끝 관절각(rad) | 길 전체 최소 간격(m) | D06-5 경로 표 |
| `gap_violation(clearance, previous, dt)` | 지금·직전 간격(m), 그 사이 시간(s) | 간격 − 다가가는 속도 × 0.60 s가 사람 50 mm 미만이면 True | R-10, D06-5 |
| `encoder_fault(q_command, q_encoder, limit_rad)` | 명령 관절각(중력 보상 제외)·엔코더 관절각(rad), 임계(rad) | 고장 여부 | D08 H-05, U-12 |
| `link_alive(last_heartbeat_s, t, timeout_s)` | 마지막 PC 신호 시각(s), 지금 시각(s), 제한 시간(s) | 연결 정상인가 | R-18, D06-5 S6 |
| `hold_command(model, data)` | 지금 자세 | 자세를 유지하는 명령(0으로 보내지 않는다) | R-11 |
| `brake_command(state, joint_speed, still_s, probe)` | 상태, 관절 속도(rad/s), 속도 0 지속 시간(s), 탐침 요청 | J2·J3 풀기·걸기 2개 | R-19, D06-5 브레이크 |
| `j2_within_soft_limit(q_goal)` | 이동 목표 관절각 6개(rad) | J2가 소프트 한계 안인가 | D06-3 끼임 25 mm |
| `lock_state(closed, last_valid_s, t, timeout_s)` | 잠금 판독, 마지막 유효 판독 시각(s), 지금 시각(s) | `locked`·`unlocked`·`unknown` | R-20, D08 H-21 |
| `LoopWatchdog` (`kick`·`poll`·`driver_enable`·`restart`) | 네 단계가 끝난 걸음의 시각(s) | 드라이버 enable 차단 여부 | R-21, D08 H-24 |

## 규칙

| 번호 | 코드가 지킬 것 | 테스트 |
|---|---|---|
| R1 | `encoder_fault`: 명령과 엔코더의 오차가 임계 이하면 False, 초과하면 True다 | 없음 (D04 U-12 계획만 있음) |
| R2 | `encoder_fault`의 지속 조건은 한 걸음(2 ms)으로 시작한다 (D09 제안, 확인 필요) | 없음 |
| R3 | `clearances`·`path_clearances`: 물건·책상 40 mm(R-08)·사람 50 mm(R-10) 간격을 잰다 | 없음 (D04 U-10) |
| R4 | `gap_violation`: 다가가는 속도는 0 아래로 두지 않고, 일찍 감지 0.60 s를 더해 본다 | 없음 (D04 U-11) |
| R5 | `link_alive`: 마지막 신호 뒤 제한 시간(0.4 s)이 지나면 False다 | 없음 (D04 U-17) |
| R6 | `hold_command`: 정지 명령은 `ctrl = 0`이 아니라 지금 자세 유지 명령이다 | 없음 (D04 U-13) |
| R7 | `brake_command`: J2·J3만 풀고 걸며, 속도 0이 0.3 s 이어지면 건다. J4·J5 값은 없다 | 없음 (D04 U-19) |
| R8 | `j2_within_soft_limit`: 이동 목표의 \|J2\|가 1.0382 rad 이하면 True (숙이기·고개 내밀기는 이동 목표가 아니라 이 검사의 대상이 아니다) | `tests/unit/test_j2_soft_limit.py::test_boundary_is_25mm_and_symmetric`, `test_limit_is_applied_as_soft_limit_only`, `test_reference_paths_are_outside_and_not_real_moves` |
| R9 | `lock_state`: 판독이 신선하고(0.1 s 안) 닫혔을 때만 `locked`. 열림이면 `unlocked`, 판독 없음·오래됨·이력 없음이면 `unknown` | `tests/fsm/test_mount_lock.py::test_lock_state_needs_fresh_closed_reading` |
| R10 | `LoopWatchdog`: 네 단계(안전 감시·정지 적용·상태 기계·제어)를 순서대로 끝낸 걸음만 먹이로 인정하고, 일정 시간 없으면 걸린 뒤 핀 지연을 더해 enable을 차단한다. `restart` 전까지 풀리지 않는다 | `tests/unit/test_loop_watchdog.py::test_stalled_loop_cuts_enable_within_limit`, `test_healthy_loop_never_cuts`, `test_kick_from_independent_timer_does_not_hide_stall`, `test_cut_is_latched_until_restart` |

## 설정값

- `encoder_fault`의 임계는 인자다. D09의 제안값은 12비트 양자화 네 칸(약 0.00614 rad)이며 아직 확정 아니다("확인 필요"로 남아 있다).
- `j2_within_soft_limit`의 1.0382 rad는 `config/arm.toml` `[joint]`와 `models/exterior_v4/overrides.json`의 값과 같다.
- `lock_state`의 제한 시간 0.1 s(`LOCK_SIGNAL_TIMEOUT_S`)는 제안값(확인 필요)이다.
- 간격 50 mm·40 mm, 일찍 감지 0.60 s, 연결 제한 0.4 s는 `config/arm.toml` `[safety]`·`[link]`에 있다.

## 하지 않는 것

- 상태 전이와 팝업을 하지 않는다. 정지는 상태 기계(`decision/fsm.py`)가 내린다.
- S0에서 엔코더 오차를 고장으로 보지 않는다. 설치 중 끼임은 `control/install.py`의 `install_pinch`(TR-50)가 본다.
- `LoopWatchdog`는 시뮬레이션 논리 모델이다. 하드웨어 watchdog·핀을 보장하지 않는다(R-21, D08 H-24).
- 이 값(`encoder_fault` 임계)을 브레이크·끼임 판정에 쓰지 않는다(D09).
