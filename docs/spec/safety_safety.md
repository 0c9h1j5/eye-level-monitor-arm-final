# 코드 명세 — safety/safety

> 작성 최현준 · 검토 최현준
> 상태 검토 · 근거 D08·D06-3

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| link_alive, power_source, gap_violation, working_limits, normal_goal, LoopWatchdog | 신호 시각(s), 전원, 간격(m), 관절각(working_limits는 °, normal_goal은 rad), 단계 완료 시각(s) | 연결·전원·위반·정지 판정 | D08·D06-3 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 기한에 도달하거나 신호가 없으면 끊김이다(R-18). | D08·D06-3 | test_heartbeat.py |
| 2 | 외장 우선, 정전 때만 예비 전원, 모두 잃으면 공급 없음(R-19). | D08·D06-3 | test_power.py |
| 3 | 물건 40 mm와 사람 50 mm 미만 및 접근 예측 위반을 감지한다(R-08·10). | D08·D06-3 | test_hold.py |
| 4 | working_limits는 v14의 J2·J3·J5 관절별 범위를 확인한다(경계 포함). 큰 접힘의 관절 연동 조건은 설계안이며 미구현이다. | D08·D06-3 | test_motion.py(관절별 범위만), 연동 조건 없음 |
| 5 | 한 걸음 전체 완료만 인정하고 중단 시 정지·유지를 요청한다(R-21 제안). | D08·D06-3 | test_loop_watchdog.py |
| 6 | 엔코더 오차 임계를 넘으면 고장으로 본다(H-05, 임계 미확인). | D08·D06-3 | 없음 |
| 7 | normal_goal은 관절각 6개(rad)의 수와 유한성, 최종 외형 모델 v14의 6축 범위(J1 ±170, J2 −35~+20, J3 −164.2~+58.5, J4 −43~+48, J5 ±93, J6 ±92°)를 검사한다. 설정 한계를 라디안으로 바꿔 비교하며 경계는 포함한다. 큰 접힘의 관절 연동 조건은 아직 넣지 않았다. | D06-3 | test_fsm_recline.py |

## 설정값

[arm.toml](../../config/arm.toml)의 joint·link·safety 값을 쓴다.

## 하지 않는 것

장면 직접 접근·구동기 제어
