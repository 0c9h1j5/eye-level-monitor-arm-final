# 코드 명세 — decision/fsm.py

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D06-5 전이표 TR-01~63, D06-6 모듈 표, D04 S 시험

일부만 구현돼 있다. 기대기 출발 순서(TR-07, 09~19, 51~58), 숙이기 경고(TR-21), 잠금 전이(TR-61~63)와 S3의 정지 전이가 구현돼 있고, 나머지는 `NotImplementedError`를 낸다. 점검 결과는 [decision_fsm_check.md](decision_fsm_check.md)에 있다.

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| `Fsm.__init__()` | — | S0 설치·등록 상태 | D06-5 상태 |
| `Fsm.step(obs)` | `Observation`(시각 s, 사람 상태, 사건, 균형·연결·고장 입력) | `Command`(상태 이름, 행동, 메시지, PC 경고음 요청) | D06-5 전이표·우선순위 |

## 규칙

| 번호 | 코드가 지킬 것 | 테스트 |
|---|---|---|
| R1 | 시작 상태는 S0이다. 아직 구현하지 않은 상태에서 `step`을 부르면 `NotImplementedError`를 낸다 | `tests/fsm/test_fsm_recline.py::test_other_states_are_still_empty`, `tests/fsm/test_mount_lock.py::test_s3_without_lock_problem_is_still_unimplemented` |
| R2 | 조건이 겹치면 버튼 > 연결 끊김 > 잠금 상실(이동 중만) > 엔코더 오차 > 간격 순으로 따른다 | `test_stop_priority_button_first`, `test_stops_win_over_palm_and_retreat` (`tests/fsm/test_fsm_recline.py`), `test_stop_priority_button_and_link_over_lock` (`tests/fsm/test_mount_lock.py`) |
| R3 | 잠금 상실은 엔코더 오차·간격보다 먼저 S11로 보낸다 (TR-62 우선순위) | 없음 (잠금과 엔코더·간격을 동시에 주는 시험이 없다) |
| R4 | S1에서 자세 변화가 오면 S2 제안("맞출까요?"), S2에서 10 s 신호가 없으면 S1, 얼굴이 1 s 넘게 안 보이면 S1이다 (TR-07·14·15) | `test_full_sequence_needs_second_palm`, `test_no_second_palm_holds_where_it_retreated`, `test_absent_stops_and_returns_to_waiting` (`tests/fsm/test_fsm_recline.py`) |
| R5 | 기대기 자리에서의 손바닥은 화면 후퇴(S10)부터 시작하고, 두 번째 손바닥이 있어야 S3 맞춤으로 간다 (TR-51~58) | `test_palm_at_recline_screen_retreats_first`, `test_no_second_palm_holds_where_it_retreated` |
| R6 | 숙이기 경고(TR-21)는 화면을 유지하고 같은 숙이기에는 한 번만 팝업·경고음을 요청한다. 손바닥과 겹쳐도 경고가 먼저다 | `tests/fsm/test_lean_warning.py::test_pending_palm_and_button_priority`, `test_mujoco_lean_warning` |
| R7 | 잠금이 확인되지 않으면 이동·후퇴를 시작하지 않고 팝업을 요청한다 (TR-61). 이동 중 잠금이 열리면 S11 정지(잠금)이며, 잠금 확인 + 새 손바닥이 있어야 S1로 돌아온다 (TR-62·63) | `tests/fsm/test_mount_lock.py::test_unconfirmed_lock_blocks_move_on_palm_and_pops_up`, `test_signal_lost_while_retreating_stops`, `test_stop_state_needs_lock_and_new_palm_and_ignores_absence` |
| R8 | S3에서는 정지 전이(버튼 TR-26·연결 TR-27·엔코더 TR-28·간격 TR-29)만 구현돼 있다 | 잠금 상실로 S3 → S11만 있음: `test_signal_lost_while_fitting_stops`. 나머지는 없음 |
| R9 | 고개 내밂 알림(TR-08)은 아직 없다. `events.head_forward`를 쓰지 않는다 | 없음 |

## 설정값

- 코드 상수: `PROPOSE_S` 10.0 s(R-05 제안 대기), `BRAKE_LEAD_S` 0.1 s, `RETREAT_S` 2.0 s. `config/arm.toml`에는 아직 없다.
- 문구 문자열(잠금 팝업 등)은 코드에 있다.

## 하지 않는 것

- 시간 판정(자세 변화 3 s·얼굴 1 s·연결 0.4 s)은 하지 않는다. `perception/posture.py`와 `safety/safety.py`가 만든 값을 `Observation`으로 받는다.
- 팝업을 직접 띄우지 않는다. `Command.message` 값만 돌려준다.
- 이동 명령을 직접 만들지 않는다. 행동 이름(`plan`·`retreat`·`hold`)만 돌려준다. 다만 브레이크 풀기 값(`RELEASE`)은 `Command.brake_release`에 직접 넣는다. 설계(D06-5·D06-6)에서는 이 값이 `safety.brake_command`의 일이며, 어긋난 지점은 [structure.md](../structure.md) 마지막 절에 적었다.
- 미구현: S0 전체 전이, S3의 진행·도착·시간 초과, S4·S6~S9에서 나가는 전이, TR-08.
