# 명세 점검 — perception/posture

[명세](./perception_posture.md) · D03 R-13 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| R1~R5 | PostureMonitor | test_posture_monitor.py | 2026-12-29 기준 교체·억제와 경계 확인 |
| R6~R10 | LeanDetector.update | test_lean_warning.py | 경계, 시간 초기화, 실제 회귀 장면의 경고 확인 |
| R11 | LeanDetector.update | test_single_missing_frame_restarts_timer | 한 표본 소실 뒤 숙임·자세 변화·내밂 타이머 초기화 확인 |
| R12 | LeanDetector의 설정 읽기 | test_lean_warning.py | 80 mm·3초·150 mm 설정과 경고 동작 확인 |
