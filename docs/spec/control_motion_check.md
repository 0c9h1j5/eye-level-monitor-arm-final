# 명세 점검 — control/motion

[명세](./control_motion.md) · D06-5·R-03 · 2026-12-22 재점검

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | time_profile | test_motion.py | 통과 |
| 2 | plan_move, joint_command, alignment_error | 없음 | 장면 형식 인자를 제거했다. 계산은 미구현이다. |
| 3 | interlock_waypoints | test_interlock.py | 직선 통과 시 목표만, 기대기 → 쉬기는 J4 0°로 먼저 내림, min 값이 막히면 표의 최소 상한(0°)까지 내림, 끝점이 어기면 None. 대표 자세 20개 전환 모두 계획됨 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.
