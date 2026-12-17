# 명세 점검 — decision/fsm

[명세](./decision_fsm.md) · D06-5·D08 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | step / S0, _normal | test_install.py | 통과 |
| 2 | _normal / shoulder_forward | test_lean_warning.py | 통과 |
| 3 | _normal / S10, reserve_ok | test_fsm_recline.py | 통과 |
| 4 | _emergency / S6 | test_hold.py | 통과 |
| 5 | _emergency / outage | test_hold.py | 통과 |
| 6 | step / unpowered, _emergency | test_hold.py | 통과 |
| 7 | step / S9 | test_fsm_recline.py·test_hold.py | 통과 |
| 8 | step / _resume | test_install.py | 통과 |
| 9 | _normal / normal_goal | test_fsm_recline.py | 통과 |
| 10 | _emergency / blocked | test_hold.py | 통과 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.
