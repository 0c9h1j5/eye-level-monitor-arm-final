# 명세 점검 — safety/safety

[명세](./safety_safety.md) · D08·D06-3 · 2026-12-22 재점검

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | link_alive | test_heartbeat.py | 통과 |
| 2 | power_source | test_power.py | 통과 |
| 3 | gap_violation | test_hold.py | 통과 |
| 4 | working_limits | test_motion.py | 기구 범위 통과 |
| 5 | LoopWatchdog | test_loop_watchdog.py | 통과 |
| 6 | encoder_fault | 없음 | 미구현, 임계 미확인 |
| 7 | normal_goal | test_fsm_recline.py·test_interlock.py | J3 운전 상한 56.6°·J5 93° 경계 승인, 허용 오차 밖·기구 상한 58.5° 거부, 대표 자세 5개 승인 |
| 8 | interlock_ok | test_interlock.py | 쉬는 자세(두 경계 위)와 1e-12 rad·tol/2 오차 승인, J2별 J4 경계 안팎, J3 +41.1° 경계, \|J5\| 예외 없음 확인 |
| 9 | j4_interlock_max_deg | test_interlock.py | 표본 위·사이·범위 밖 값 확인 |
| 10 | interlock_segment_ok | test_interlock.py·test_interlock_routes.py | 끝은 지키고 가운데서 넘는 직선, J2 표본 경계에서 넘는 직선 검출. 정전 복귀 230경로 모든 구간 통과 |
| 11 | normal_route | test_interlock.py·test_fsm_interlock.py | 대표 자세 20개 전환 길 통과, 빈 길 거부 |
| 12 | tof_nearest | test_sensor_missing.py·test_sensor_missing_hold.py | 값 하나라도 없음·nan·inf·0 이하·개수 다름이면 nan → gap_violation 위반 → 판단 층 S7 정지. 값이 돌아와도 제거 확인·새 승인 전에는 움직이지 않음. 근거리 빈틈은 이 판정 밖 |
| 13 | six_axis_ok | test_safety_counterexamples.py | J3 ≤ 0° 손목 전 범위, J3 > 0° J5·J6 0°만, 반례 2개 거부 |
| 14 | tof_nearest(나이·고장) | test_safety_counterexamples.py | 오래된 값·고장·결측이면 S7까지 |
| 17·18 | recovery_segment_ok, six_axis_segment_ok | test_path_stop.py | 되돌림 구간, 구간 여섯 축 |
| 15·16 | 명세 | 없음 | 코드 없음(안착 예외 수치·두 번째 정지 수단 범위) |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.

## 2026-12-28 개정 점검

J6 영향, J5 한도 양쪽과 두 끝점 사이 초과를 거부. [하강과 경로 시험](../../tests/fsm/test_descent.py)과 [통합 대본](../../tests/system/test_run.py) 통과. 자동 회복과 실제 간격 감지는 확인 대상 밖이다.

## 공개 전 재시험

test_path_stop에서 악화되는 J3 경로 거부와 기존 저속 복구 승인을 확인했다. [결과](../D13_checks.md)
