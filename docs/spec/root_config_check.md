# 명세 점검 — config.py

[명세](root_config.md) · D09 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | DEFAULT_CONFIG | test_power.py | 통과 |
| 2 | load_config(path) | 없음 | 경로 인자 처리만 검토 |

## 2026-12-28 개정 점검

J1~6 한도, 55.4° 경유와 1.2° 접근. [하강과 경로 시험](../../tests/fsm/test_descent.py)과 [통합 대본](../../tests/system/test_run.py) 통과. 자동 회복과 실제 간격 감지는 확인 대상 밖이다.

## J2 경유점 시험

설정의 power.setback_j2_deg와 하강 경유점을 [하강 시험](../../tests/fsm/test_descent.py)에서 대조한다. [평상 전환 시험](../../tests/unit/test_pose_routes.py)은 쉬기에서 기대기 12.5175초, 후퇴 12.5048초와 역방향 순서를 확인한다. 기존 쉬기와 장면 서기 사이 평상 이동은 양방향에서 머그컵과 최소 36.85 mm로 40 mm에 미달한다. 통합 실행은 이 간격을 자동으로 검사하지 않는다.
