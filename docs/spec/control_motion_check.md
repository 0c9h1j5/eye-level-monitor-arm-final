# 명세 점검 — control/motion

[명세](./control_motion.md) · D06-5·R-03 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | time_profile | test_motion.py | 통과 |
| 2 | plan_move, joint_command, alignment_error | 없음 | 장면 형식 인자를 제거했다. 계산은 미구현이다. |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.
