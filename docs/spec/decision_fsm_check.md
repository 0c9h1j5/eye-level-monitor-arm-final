# 명세 점검 — decision/fsm

[명세](./decision_fsm.md) · D06-5·D08 · 2026-12-22 재점검

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | step / S0, _normal / 등록 상태 보존 | test_install.py | 등록 전 제안·후퇴·계획 실행 차단, 등록 뒤 별도 손바닥으로 계획과 이동 확인 |
| 2 | _normal / shoulder_forward | test_lean_warning.py | 통과 |
| 3 | _normal / S2·S3·S10, reserve_ok | test_fsm_recline.py | 맞춤·기대기·후퇴 모두 승인 때·첫 이동 전·이동 중 용량 부족에서 정지와 경고 확인. 이동 중 사용자 부재가 겹쳐도 용량 부족 경고 확인 |
| 4 | _emergency / S6 | test_hold.py | 통과 |
| 5 | _emergency / outage | test_hold.py | 정전 첫 관측·정지 대기·막힘·재승인 대기 중 단락·지지 이력 보존, 첫 정지 관측의 기한 초과(받침 확인·재승인 대기 관측 포함 즉시 경고), 2 ms 걸음 205~706번째, 늦은 재승인은 정지 지연 아님, 정지 대기 1 s 감시, 기한 직전·정각·직후(정수 초와 2 ms 걸음), 네 확인 하나씩 누락, 확인 대기 중 기한 진행과 신호 소실 뒤 재개, 상충 신호 재하강 금지, 차단 뒤 입력 확인. 물리 순서와 측정 수단은 미검증 |
| 6 | step / unpowered, _emergency | test_hold.py | 통과 |
| 7 | step / S9, 막힌 계획 S7 | test_fsm_recline.py·test_hold.py·test_install.py | 해제·제거 확인과 같은 관측의 손바닥 거부, 다음 관측 재승인, 막힘 경고음, 해 없음·토크 복귀 확인 |
| 8 | step / _resume | test_install.py | 통과 |
| 9 | _normal / _plan_safe(normal_goal·normal_route) | test_fsm_recline.py·test_fsm_interlock.py | 통과. 운전 상한·연동 밖 목표, 연동을 어기는 지날 자세, 받침 쪽을 지나는 직선 길, 운전 범위 밖 출발 자세는 S7로 거부하고 J4 먼저 내리는 길은 받는다(2026-12-22) |
| 10 | _emergency / blocked | test_hold.py | 통과 |
| 11 | step / 제거·정지 확인, 정지 입력 해제, _emergency / 재승인 | test_hold.py | 정전·단절에서 제거·첫 정지 확인이나 정지 입력 해제와 같은 관측의 손바닥 거부, 이후 무입력 시 유지 및 재승인 시 하강 잔여 시간 확인 |
| 12 | _normal / head_forward | 없음 | 미구현 |
| 13 | step / _follow_off, _normal | test_follow.py | 손바닥 맞춤 승인으로 켜짐, 끄기 입력·정지 입력·연결 끊김·정전·사람 없음에서 꺼짐, 새 상태 기계는 꺼짐, 꺼진 뒤 자세 변화는 다시 제안 |
| 14 | _follow_start | test_follow.py | 멀어지는 이동은 알아챈 관측에서 바로 `stored`, 다가감·판정 불가는 1 s 유지 뒤 `measured`, 3 s 자세 변화 이벤트도 출발 조건, 용량 부족이면 출발 안 함 |
| 15 | _normal / S3 person_closing | test_follow.py | 되돌아오면 S1 정지, 1 s 유지 뒤 다시 계획 |
| 16 | _normal / S3 보정 | test_follow.py | 선 뒤 1 s에 `measured`로 한 번만 다시 계획, 먼저 기준에 들면 보정 없음 |
| 17 | _normal / S3 blocked | test_follow.py | 기대기 출발이 막히면 S10 후퇴, 다른 출발은 S7 |
| 18 | _normal | test_follow.py | 숙임은 경고만, 간격 위반은 S7 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.
