# 명세 점검 — config.py

[명세](root_config.md) · D09 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | DEFAULT_CONFIG | test_power.py | 통과 |
| 2 | load_config(path) | 없음 | 경로 인자 처리만 검토 |

## 2026-12-28 개정 점검

J1~6 한도, 55.4° 경유와 1.2° 접근. [하강과 경로 시험](../../tests/fsm/test_descent.py)과 [통합 대본](../../tests/system/test_run.py) 통과. 자동 회복과 실제 간격 감지는 확인 대상 밖이다.
