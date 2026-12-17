# 명세 점검 — decision/fsm

[명세](./decision_fsm.md) · D06-5·D08 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | step / S0, _normal / 등록 상태 보존 | test_install.py | 등록 전 제안·후퇴·계획 실행 차단, 등록 뒤 별도 손바닥으로 계획과 이동 확인 |
| 2 | _normal / shoulder_forward | test_lean_warning.py | 통과 |
| 3 | _normal / S3·S10, reserve_ok | test_fsm_recline.py | 승인 전·첫 이동 전·이동 중 용량 부족에서 기대기·후퇴 정지와 경고 확인. 이동 중 사용자 부재가 겹쳐도 용량 부족 경고 확인 |
| 4 | _emergency / S6 | test_hold.py | 통과 |
| 5 | _emergency / outage | test_hold.py | 통과 |
| 6 | step / unpowered, _emergency | test_hold.py | 통과 |
| 7 | step / S9 | test_fsm_recline.py·test_hold.py | 통과 |
| 8 | step / _resume | test_install.py | 통과 |
| 9 | _normal / normal_goal | test_fsm_recline.py | 통과 |
| 10 | _emergency / blocked | test_hold.py | 통과 |
| 11 | step / 제거·정지 확인, 버튼 해제, _emergency / 재승인 | test_hold.py | 정전·단절에서 제거·첫 정지 확인이나 버튼 해제와 같은 관측의 손바닥 거부, 이후 무입력 시 유지 및 재승인 시 하강 잔여 시간 확인 |
| 12 | _normal / head_forward | 없음 | 미구현 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.
