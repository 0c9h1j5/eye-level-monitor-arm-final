# 코드 명세 — safety/safety

> 작성 최현준 · 개정 검토 대기
> 상태 작성 · 근거 D08·D06-3

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| link_alive, power_source, gap_violation, working_limits, normal_goal, LoopWatchdog | 신호 시각(s), 전원, 간격(m), 관절각(working_limits는 °, normal_goal은 rad), 단계 완료 시각(s) | 연결·전원·위반·정지 판정 | D08·D06-3 |
| j4_interlock_max_deg | J2(°) | 큰 접힘 구간의 J4 상한(°) | D06-3·D08 H-04 |
| interlock_ok | 관절각 6개(rad) | J3 운전 상한과 큰 접힘 연동을 지키는지 | D06-3·D08 H-04 |
| interlock_segment_ok | 출발·도착 관절각 6개(rad) | 두 자세를 잇는 관절 공간 직선 전체가 정상 범위와 연동을 지키는지 | D06-3·D08 H-04 |
| normal_route | 출발 관절각, 차례로 지날 자세들(rad) | 길 전체가 정상 범위와 연동을 지키는지 | D06-3·D06-5 |
| tof_nearest | 화면 아래 거리 센서 값들(m, 없으면 None), 값의 나이(s), 고장 표시 | 가장 가까운 값(m). 값이 모자라거나 이상하거나 오래됐거나 고장이면 nan | D08 H-02·R-08 |
| six_axis_ok | 관절각 6개(rad) | 여섯 축 형상 규칙을 지키는지 | D06-3·D08 H-04 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 기한에 도달하거나 신호가 없으면 끊김이다(R-18). | D08·D06-3 | test_heartbeat.py |
| 2 | 외장 우선, 정전 때만 예비 전원, 모두 잃으면 공급 없음(R-19). | D08·D06-3 | test_power.py |
| 3 | 물건 40 mm와 사람 50 mm 미만 및 접근 예측 위반을 감지한다(R-08·10). | D08·D06-3 | test_hold.py |
| 4 | working_limits는 최종 외형 모델의 J2·J3·J5 **기구 범위**를 확인한다(경계 포함, J3 −164.2~+58.5°). 운전 상한과 연동은 normal_goal이 본다. | D08·D06-3 | test_motion.py |
| 5 | 한 걸음 전체 완료만 인정하고 중단 시 정지·유지를 요청한다(R-21 제안). | D08·D06-3 | test_loop_watchdog.py |
| 6 | 엔코더 오차 임계를 넘으면 고장으로 본다(H-05, 임계 미확인). | D08·D06-3 | 없음 |
| 7 | normal_goal은 관절각 6개(rad)의 수와 유한성, 최종 외형 모델의 6축 기구 범위(J1 ±170, J2 −35~+20, J3 −164.2~+58.5, J4 −43~+48, J5 ±93, J6 ±92°)를 검사한다. 설정 한계를 라디안으로 바꿔 비교하며 경계는 포함한다. 그다음 interlock_ok를 지켜야 한다. | D06-3 | test_fsm_recline.py·test_interlock.py |
| 8 | interlock_ok: J3는 운전 범위 −85°~+56.6°(설정 `joint.j3_operating_min_deg`·`j3_operating_max_deg`, 하한은 2026-12-22 확정)를 벗어나지 않는다. J3가 +41.1°(설정 `interlock.j3_above_deg`)보다 크면 J4 ≤ j4_interlock_max_deg(J2)여야 한다. 두 비교 모두 부동소수 허용 오차 1e-6°(설정 `interlock.tol_deg`)를 둬 쉬는 자세(J2 +20, J3 +56.6, J4 0)가 경계에서 거부되지 않게 한다. J5·J6 값과 무관하게 같은 경계를 쓴다(\|J5\| ≥ 88° 예외는 쓰지 않는다). | D06-3·D08 H-04, MuJoCo `j3_soft_limit_56_6` | test_interlock.py |
| 9 | j4_interlock_max_deg: 설정 표(J2 −35·−20·−10·0·+10·+20°에서 J4 +8·+8·+7·+6·+4·0°)를 쓴다. 표본 사이 J2는 양 끝 표본 값 중 작은 값을 쓰고, 표본 위의 J2는 이웃 두 구간 중 작은 값을 쓴다(근거 없는 구간은 보수적으로). 범위 밖 J2는 끝 표본으로 자른다. | D06-3, MuJoCo `j3_soft_limit_56_6` | test_interlock.py |
| 10 | interlock_segment_ok: 두 끝이 normal_goal을 지키고, 직선 위에서 J2가 표본 각도를 지나는 점과 J3가 +41.1°를 지나는 점으로 나눈 각 구간에서 J4 양 끝값이 그 구간의 J4 상한 이하여야 한다. 표본 간격에 기대지 않는 정확한 판정이다. | D06-3·D06-5 | test_interlock.py |
| 11 | normal_route: 출발 자세와 지날 자세들을 차례로 이은 모든 구간이 interlock_segment_ok여야 한다. 지날 자세가 없으면 거부한다. | D06-5 | test_interlock.py·test_fsm_interlock.py |
| 12 | tof_nearest: 센서 값 수가 설정(`safety.tof_count`, 2개)과 다르거나, 하나라도 None·유한하지 않음·0 이하이면 nan을 돌려준다. nan은 gap_violation에서 위반이라 **센서 값이 없으면 움직이지 않는다**(판단 층은 S7 정지). 값이 모두 있으면 가장 작은 값이다. 두 센서 사이와 양 끝 근거리 빈틈은 이 함수로 메우지 못한다(D08 남은 위험). | D08 H-02·R-08 | test_sensor_missing.py |
| 13 | six_axis_ok: J3가 `interlock.j3_wrist_free_max_deg`(0°)보다 크면 J5·J6는 0°(허용 오차 `interlock.tol_deg`)여야 한다. J3 ≤ 0°는 손목 전 범위를 받는다. 근거는 STEP 메시 격자 검사(J3 −20~+56.6°, J2 표본 6개, J4 표본, J5·J6 0·2·5·10·15·30·60·90°)와 무작위 4,500자세 검사(규칙 통과·메시 교차 0)다. 규칙은 메시보다 엄하다(J3 +10°에서 J6 30°까지는 메시상 닿지 않는다). | D06-3·D08 H-04 | test_safety_counterexamples.py |
| 14 | tof_nearest는 값의 나이가 `safety.tof_max_age_s`(0.1 s)를 넘거나 고장 표시가 참이어도 nan이다. 센서 값 → 간격 판정 → 판단 층 S7까지 종단 시험을 둔다. | D08 H-02 | test_safety_counterexamples.py |
| 15 | **안착 전용 근접 예외(명세만, 코드 없음).** 쉬는 자세 안착 때만 28.52 mm 근접 금지를 풀어 화면 아랫면이 받침 패드 앞면 한 곳에 닿도록 허용한다. 마지막 접근은 J3만 1.20°를 1 °/s·2 °/s²로 움직이고(55.4° → 56.6°. 설정의 approach_deg 1.87°는 이전 검산용), 패드 밖 기둥·받침과의 거리는 5.5 mm 이상을 지켜야 한다(받침을 높이기 전 형상의 화면–기둥 5.55 mm, 최종 높이 재측정 필요). 접촉 신호·단락 응답이 순서에 맞지 않으면 차단하지 않고 버틴다(decision_fsm 5 (다)). 스위치 행정과 실제 하중 이관은 실물 확인 항목이다. | D03 R-08·R-19, D06-3 | 없음 |
| 16 | **두 번째 정지 수단(명세).** 받침 정지 버튼은 두지 않는다. 제어 보드가 화면 아래 거리 센서 2개를 PC 없이 직접 읽어 간격 판정을 하므로, 센서 앞에 손을 대면 PC와 무관하게 S7로 멈춘다. 범위는 각 센서의 60° 시야 안이고, 화면 아래 0.265 m 안의 두 센서 사이(50 mm에서 가운데 약 248 mm)와 양 끝, 화면 위·옆·뒤는 이 수단으로 멈출 수 없다. 정지 입력만 죽는 고장은 생존 신호의 정지 입력 장치 상태로 찾는다(decision_fsm 23). | D08 H-08·H-02 | test_safety_counterexamples.py(장치 상태만) |
| 17 | recovery_segment_ok·mechanical_ok: 운전 하한 밖(J3 < −85°, 기구 범위 안)에서 켜졌으면, 다른 관절은 그대로 두고 J3만 올려 운전 범위 안(normal_goal·six_axis_ok)으로 가는 구간만 받는다. | D06-4 정지 감속 | test_path_stop.py |
| 18 | six_axis_segment_ok: 직선 구간에서 J3가 경계(0°)를 넘는 부분이 있으면 양 끝 J5·J6가 0°여야 한다(끝점만 보면 구간 중간을 놓친다). | D06-3 | test_path_stop.py·test_safety_counterexamples.py |

## 설정값

[arm.toml](../../config/arm.toml)의 joint·interlock·link·safety(간격·거리 센서 수) 값을 쓴다.

## 하지 않는 것

장면 직접 접근·구동기 제어. 책상 충돌(72조합 18건)과 물건 간격은 연동으로 막지 않는다(거리 센서·간격 판정 몫).

## 2026-12-28 변경 기준 (이전 설명보다 우선)

모든 목표와 직선 구간에서 여섯 축 중력 토크 절댓값에 1.35를 곱해 사양·전류 중 낮은 한도와 비교한다. 구간 안을 보증하지 못해도 거부한다.
