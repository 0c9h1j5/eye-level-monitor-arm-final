# 명세 점검 — safety/safety

[명세](./safety_safety.md) · D08·D06-3 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | link_alive | test_heartbeat.py | 통과 |
| 2 | power_source | test_power.py | 통과 |
| 3 | gap_violation | test_hold.py | 통과 |
| 4 | working_limits | test_motion.py | 관절별 범위 통과. 관절 연동 조건은 미구현·시험 없음 |
| 5 | LoopWatchdog | test_loop_watchdog.py | 통과 |
| 6 | encoder_fault | 없음 | 미구현, 임계 미확인 |
| 7 | normal_goal | test_fsm_recline.py | J3 58.5°·J5 93° 경계와 라디안에서 바로 바깥인 계획의 승인·거부 확인 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.
