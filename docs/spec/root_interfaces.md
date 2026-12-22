# 코드 명세 — root/interfaces

> 작성 최현준 · 검토 최현준
> 상태 검토 · 근거 D06-6·R-16~19

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| SelfCheck, Observation, Command | 기동·연결·전원·정지·경로 관측 | 행동, 전원, 기한(s), 휴식 목표(°) | D06-6·R-16~19 |
| PersonState.button_pressed, Observation.button | PC 정지 단축키·화면 정지 입력(이름은 기존 그대로) | bool | D03 R-11·12 |
| MovePlan | 계획 결과, 목표·출발 관절각(rad), 지날 자세들(rad) | 이동 계획 | D06-5·D08 H-04 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 미확인 관절은 None, 외장 전원 하강의 시간은 미확인으로 전한다. | D06-6·R-16~19 | test_hold.py |
| 2 | 기동 확인을 받기 전에는 이동을 허용하지 않는다. | D06-6·R-16~19 | test_install.py |
| 3 | Observation은 쉬는 자세 받침의 무전원 지지 확인(`rest_supported`)과 J2·J3·J4 단락 제동 전환 확인(`brake_shorted`)을 따로 전한다. 기본값은 미확인(False)이다. `rest_supported`는 J1 기둥 받침 패드 포켓 안 접촉 스위치(패드가 1~2 mm 눌리면 닫힘)의 신호로 정한다(v14r, 2026-12-22). 실물은 미검증이며 시뮬레이션에서는 입력값이다. | D08·R-19 | test_hold.py |

| 4 | MovePlan은 결과·목표(`q_goal`) 외에 출발 자세(`q_from`, 기본 None)와 목표 전에 차례로 지날 자세(`waypoints`, 기본 빈 묶음)를 전한다. `q_from`이 None이면 길 구간 판정 없이 지날 자세와 목표만 판정한다. | D06-5·D08 H-04 | test_fsm_interlock.py |

## 설정값

별도 수치 없음

## 하지 않는 것

물리 계산
