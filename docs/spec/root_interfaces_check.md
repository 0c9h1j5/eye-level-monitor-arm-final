# 명세 점검 — root/interfaces

[명세](./root_interfaces.md) · D06-6·R-16~19 · 2026-12-22 재점검

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | Command | test_hold.py | 통과 |
| 2 | SelfCheck | test_install.py | 통과 |
| 3 | Observation.rest_supported·brake_shorted | test_hold.py | 기본 미확인, 차단 조건과 상충 신호 시험에서 확인. rest_supported는 받침 패드 접촉 스위치 신호(v14r 정의, 실물 미검증) |
| 4 | MovePlan.q_from·waypoints | test_fsm_interlock.py(경유점), test_safety_counterexamples.py(출발각·현재각 누락과 불일치) | 기본값은 None과 빈 묶음이다. S3 승인 때 출발각 또는 현재각이 없으면 거부한다. |
| 5 | Observation 따라가기 입력, Command.target | test_follow.py | 기본값(끔·변화 없음·0 s·None·False)으로 기존 시험이 그대로 통과, 따라가기 시험이 새 입력을 씀 |
| 6 | Observation q_now·stop_input_ok·reserve_wait_s, Command rest_deg J1 None·short·short_brake | test_safety_counterexamples.py·test_hold.py | 기본값으로 기존 시험 통과(계획 시험은 출발각·현재 자세를 넣도록 고침) |
| 8 | PersonState.fist_new | test_fist.py | 기존 생성자의 기본값과 새 주먹 전달 확인 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.

## 2026-12-28 개정 점검

MovePlan.reason으로 대체안 설명 전달. [하강과 경로 시험](../../tests/fsm/test_descent.py)과 [통합 대본](../../tests/system/test_run.py) 통과. 자동 회복과 실제 간격 감지는 확인 대상 밖이다.

## 공개 전 재시험

Command.finish_move의 기본값은 거짓이며 정상 맞춤 완료만 참이다. test_reserve_stop으로 명령을 확인했다. [결과](../D13_checks.md)

test_reserve_stop에서 잔여 이동 표시(finishing)가 판단부까지 전달되는지 부족 경고와 재출발 여부로 확인한다.
