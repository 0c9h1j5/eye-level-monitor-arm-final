# 코드 명세 — root/interfaces

> 작성 최현준 · 개정 검토 대기
> 상태 작성 · 근거 D06-6·R-16~19

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| SelfCheck, Observation, Command | 기동·연결·전원·정지·경로 관측 | 행동, 전원, 기한(s), 휴식 목표(°) | D06-6·R-16~19 |
| Observation.button | PC 정지 단축키·화면 정지 입력(유일한 정지 입력 계약. 옛 `PersonState.button_pressed`는 지웠다) | bool | D03 R-11·12 |
| MovePlan | 계획 결과, 목표·출발 관절각(rad), 지날 자세들(rad) | 이동 계획 | D06-5·D08 H-04 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 미확인 관절은 None, 외장 전원 하강의 시간은 미확인으로 전한다. | D06-6·R-16~19 | test_hold.py |
| 2 | 기동 확인을 받기 전에는 이동을 허용하지 않는다. | D06-6·R-16~19 | test_install.py |
| 3 | Observation은 쉬는 자세 받침의 무전원 지지 확인(`rest_supported`)과 J2·J3·J4 단락 제동 전환 확인(`brake_shorted`)을 따로 전한다. 기본값은 미확인(False)이다. `rest_supported`는 J1 기둥 받침 패드 포켓 안 접촉 스위치(패드가 1~2 mm 눌리면 닫힘)의 신호로 정한다(v14r, 2026-12-22). 실물은 미검증이며 시뮬레이션에서는 입력값이다. | D08·R-19 | test_hold.py |
| 4 | MovePlan은 결과·목표(`q_goal`) 외에 출발 자세(`q_from`, 기본 None)와 목표 전에 차례로 지날 자세(`waypoints`, 기본 빈 묶음)를 전한다. S3 승인에는 출발각과 현재각이 모두 필요하며 하나라도 없으면 거부한다. | D06-5·D08 H-04 | test_fsm_interlock.py(경유점), test_safety_counterexamples.py(출발각·현재각 누락과 불일치) |
| 5 | Observation은 따라가기 입력을 전한다: 끄는 입력 `follow_off`(PC 단축키·화면 단추), 자세가 바뀌는 중 `posture_moving`, 새 자세 유지 시간 `posture_held_s`(s), 목표 경로에서 사람–화면 거리가 줄어드는지 `move_toward_person`(True·False, 판정 불가는 None), 이동 중 사람이 다시 앉거나 화면 쪽으로 오는지 `person_closing`. 기본값은 끔·변화 없음·0 s·None·False다. Command는 계획 목표 `target`("stored" 저장된 선 눈높이, "measured" 실제 눈, 기본 None)을 전한다. | D03 R-25·D06-5 | test_follow.py |
| 6 | Observation은 현재 엔코더 관절각(`q_now`, 없으면 이동 거부), 정지 입력 장치 상태(`stop_input_ok`), 보조전원 감시의 남은 대기 추정(`reserve_wait_s`)을 전한다. Command의 `rest_deg`는 J1을 None(지금 각도 유지)으로 둘 수 있고, `action`에는 단락 명령 `short`와 단락 제동 전환 `short_brake`가 있다. | D08·R-19 | test_safety_counterexamples.py |
| 7 | ReturnCheck는 정전 복귀 순서 하나의 계산 결과로, 사람 자세별 최소 거리(`person_min_m`, m), 자기·책상 충돌 표본 수, 연동 위반 표본 수, 받침 유지를 포함한 시간(s)을 전한다. | D06-4·safety_return_route | test_return_route.py |
| 8 | PersonState.fist_new는 주먹이 새로 보인 관측에서만 참인 모의 입력이다. 기본값은 False이며 카메라 인식은 미구현이다. | D03 R-26 | test_fist.py |

## 설정값

별도 수치 없음

## 하지 않는 것

물리 계산

## 2026-12-28 변경 기준 (이전 설명보다 우선)

MovePlan.reason에 면 오차 초과 대체안이나 거부 이유를 기록한다.

## 정지와 복구 보완

Command.finish_move는 S3 맞춤 정상 완료 시에만 참이다. 근거 D03·D06-5. 시험 test_reserve_stop, test_initial_fault, test_fist, test_path_stop.

## 단발 신호와 재채점

Observation.finishing은 실행기가 맞춤 완료 뒤 잔여 경로를 수행 중임을 알린다. 근거 D03·D06-5. 시험 test_pulses, test_reserve_stop, test_run.
