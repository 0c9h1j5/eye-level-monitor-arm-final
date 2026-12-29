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
| 12 | _normal / head_forward | test_safety_counterexamples.py | 한 번 알림, 승인 손바닥 무시, 이동 중이면 S1 정지 |
| 13 | step / _follow_off, _normal | test_follow.py | 손바닥 맞춤 승인으로 켜짐, 끄기 입력·정지 입력·연결 끊김·정전·사람 없음에서 꺼짐, 새 상태 기계는 꺼짐, 꺼진 뒤 자세 변화는 다시 제안 |
| 14 | _follow_start | test_follow.py | 멀어지는 이동은 알아챈 관측에서 바로 `stored`, 다가감·판정 불가는 1 s 유지 뒤 `measured`, 3 s 자세 변화 이벤트도 출발 조건, 용량 부족이면 출발 안 함 |
| 15 | _normal / S3 person_closing | test_follow.py | 되돌아오면 S1 정지, 1 s 유지 뒤 다시 계획 |
| 16 | _normal / S3 보정 | test_follow.py | 선 뒤 1 s에 `measured`로 한 번만 다시 계획, 먼저 기준에 들면 보정 없음 |
| 17 | _normal / S3 blocked | test_follow.py | 기대기 출발이 막히면 S10 후퇴, 다른 출발은 S7 |
| 18 | _normal | test_follow.py | 숙임은 경고만, 간격 위반은 S7 |
| 19 | REST_CMD, _emergency | test_hold.py·test_safety_counterexamples.py·test_return_paths.py | 하강 명령 J1 None, 230경로 끝점 J2~J6 일치·J1 출발각 |
| 20 | _need_confirm | test_safety_counterexamples.py | 정지 입력 뒤 확인 없는 손바닥 거부, 확인 뒤 S1, 연결 끊김 하강 거부, 정전은 하강 |
| 21 | _emergency / 막힘 대기 | test_hold.py·test_safety_counterexamples.py | 4 s 뒤 단락 제동(되돌리지 않음), 감시 추정 0 s면 바로, 1 s 비면 손바닥 없이 재개 |
| 22 | step / S9 | test_safety_counterexamples.py·test_fsm_recline.py | 기한 뒤 미정지는 경고하고 풀지 않음 |
| 23 | step / stop_input_ok | test_safety_counterexamples.py | 장치 이상이면 S9, 복구 뒤 손바닥으로 S1 |
| 5 (다) | _emergency / 안착 순서 | test_hold.py·test_safety_counterexamples.py | 접촉 → 단락 명령 → 응답 순서로만 차단, 도착 전 참·명령 전 응답은 고착 |
| 26 | Track | test_review2_counterexamples.py | 첫 프레임 고착·막힘, 반복 막힘 누적, 감시 추정 0, 정지 확인 전 승인, NaN·무한대·길이, 승인 뒤 변경, 중단 뒤 승인 폐기 |
| 24 | _stop_check | test_path_stop.py | 최소 시간 가장 나쁜 경로 거부, 늘린 시간 승인, 시간 없음 거부, 대표 전환 승인 |
| 25 | _plan_safe / 되돌림 | test_path_stop.py | J3만 올리는 되돌림 승인(0.10배), J2도 움직이면 거부 |
| 9 | _plan_safe | test_safety_counterexamples.py | 출발각 없음·0.5° 넘게 어긋남·현재 자세 없음 거부, 여섯 축 반례 2개 거부 |
| 26 (판단 순서) | step(_clean → Track.observe → _step → _budget → Track.commit) | test_review3_counterexamples.py | 정지 전 접촉·옛 단락 명령·숨은 단락 명령으로 차단 안 함, 외장 전원으로 안착 뒤 정전은 단락 명령부터 이어 감, 정전 직전 막힘·정지 입력도 예산에 넣음, 4.000 s 경계에서 제동 먼저, 한 표본 정지로 풀리지 않음, 진행 중 현재각 없음·NaN은 S8, 같은 내용 사본은 계속, 형식 오류는 예외 없이 거부 |
| 27 | 전체 | test_fsm_invariants.py | 2 ms 1,200개·100 ms 1,800개 순서에서 불변 조건 위반 0, 내부 오류 보호 0회. 이전 코드에 같은 시험을 돌리면 차단 순서·정지 해제·현재각·새 실행 조건이 깨지고 예외가 남 |
| 28 | _plan_safe / _return_ok | test_return_gate.py | 세 자세 모두 통과하는 복귀 순서가 있는 목표만 승인, 앉은 사람만 통과하면 S7, 판정 예외도 S7, 판정 함수가 없으면 이전과 같음 |
| 29 | _clean·_normal·_step / 주먹 정지와 해제 | test_fist.py | S-45~52 모의 전이 통과. 고정 중 S7·S8·S6·단축키 정지 후 재승인은 S1 대기, 정전은 복전 뒤에도 안착·차단까지 확인. 실제 감속 시간은 미측정 |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.

## 2026-12-28 개정 점검

계수 적용 시에만 초과하는 경우와 무계수 초과에서 외장·보조전원 모두 정지 및 화면 지지 경고. [하강과 경로 시험](../../tests/fsm/test_descent.py)과 [통합 대본](../../tests/system/test_run.py) 통과. 자동 회복과 실제 간격 감지는 확인 대상 밖이다.

test_descent.py에서 정상 이동이 가능한 손목 목표라도 하강 30초 초과 시 S7로 거부하고, 정지 버튼과 토크 과부하가 겹칠 때 S9와 최초 정지 기한을 유지함을 확인했다. 측정 경계 흔들림은 미검증이다.

## 공개 전 재시험

기동 전 과부하 해제 시 S0 복귀, 첫 정전 과부하 때 정지 대기, 보조전원 부족과 고정·부재 동시 입력을 test_initial_fault·test_fist로 확인했다. [결과](../D13_checks.md)

test_pulses에서 단발 지지·단락 응답, 기동 중 단절과 고정 시드 500회 신호 순서를 검사한다.
