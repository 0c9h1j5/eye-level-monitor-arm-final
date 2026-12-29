# 명세 점검 — control/motion

[명세](./control_motion.md) · D06-5·R-03 · 2026-12-22 재점검

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | time_profile | test_motion.py | 통과 |
| 초기 점검 2 | plan_move, joint_command, alignment_error | 없음 | 장면 형식 인자를 제거했다. 계산은 미구현이다. |
| 현재 2 | 계획·경로 명령·정렬 | test_run.py | route_command 간접 확인. joint_command 직접 시험은 없음 |
| 3 | interlock_waypoints | test_interlock.py | 직선 통과 시 목표만, 기대기 → 쉬기는 J4 0°로 먼저 내림, min 값이 막히면 표의 최소 상한(0°)까지 내림, 끝점이 어기면 None. 대표 자세 20개 전환 모두 계획됨 |
| 4 | trapezoid_duration | test_trapezoid.py·test_pose_routes.py | 앉기 → 기대기 5.28125 s(삼각 5.5625), 앉기 → 영상 각 서기 6.00 s(삼각 7.00), 쉬기 → 앉기 5.00 s(같음), 움직임 없으면 0 s |
| 5 | trapezoid_progress | test_trapezoid.py·test_pose_routes.py | 단조 증가, 관절 속도·가속 한도 이하(가장 빠듯한 관절이 한도에 닿음). 영상 눈 기준 진입 3.790 s·5.040 s |
| 6 | route_duration | test_pose_routes.py | 쉬기 → 기대기 9.81 s, → 후퇴 9.80 s, → 서기 11.07 s(J4 먼저 내림, 구간 사이 멈춤). 거꾸로도 같은 시간 |
| 8 | stop_ratio_along, stop_checked_duration | test_path_stop.py | 대표 전환 8개 시간 그대로(최대 J4 76.7 %), 가장 나쁜 경로는 최소 시간 98 % → 시간 늘려 95 % 안 |
| 7 | stop_velocity | test_stop_decel.py | 0.15 s 직선 감속, 이동각 = 시작 속도 × 0.15 ÷ 2, 근접 구역 정지 거리 24.5 mm ≤ 25.87 mm |

파이썬 논리와 회귀 시험을 대조했다. 실제 장치의 반응은 미확인이다.

## 2026-12-28 개정 점검

O4 구간과 안착 유지, 관절별 속도·가속, R-14 우선·대체·도달 불가. [하강과 경로 시험](../../tests/fsm/test_descent.py)과 [통합 대본](../../tests/system/test_run.py) 통과. 자동 회복과 실제 간격 감지는 확인 대상 밖이다.

## J2 경유점 시험

설정의 power.setback_j2_deg와 하강 경유점을 [하강 시험](../../tests/fsm/test_descent.py)에서 대조한다. [평상 전환 시험](../../tests/unit/test_pose_routes.py)은 쉬기에서 기대기 12.5175초, 후퇴 12.5048초와 역방향 순서를 확인한다. 6b3519d에서 쉬기와 장면 서기 사이 평상 이동은 양방향에서 머그컵과 최소 36.85 mm로 40 mm에 미달했다. 통합 실행은 이 간격을 자동으로 검사하지 않는다.

2026-12-28 이전 앉기 위치 기준. 접힌 쪽과 J3를 편 쪽을 관절각으로 구분해 영상·장면 서기 모두 같은 경유점을 적용했다. 앉기 직행과 양방향 순서를 검사했다. 평상 20개·하강 105건에서 물건 최소 41.49 mm, 사람 최소 114.16 mm였다. 감속 비율 최대 0.837591, 정지 비율 최대 0.726301이다. [당시 하강표](../reference/history/descent_4bf9115.md)

안착은 추가 이동이 없는 유지 계획으로 구분한다. test_descent.py에서 경로 거부와 시간 초과를 따로 확인하고 test_fsm_interlock.py에서 쉬기 목표 승인을 확인한다. test_pose_routes.py는 쉬기 출발 네 진입 시각과 1초 유지를 대조한다.

이전 각도에서의 점검이다. 대표 세 자세와 자동 목표 일치, 대표 앉기 ↔ 서기 5.565초·5.145초, 높이 여유 경계 안팎과 J2 끝점 보존을 test_pose_routes.py로 확인했다. 전체 시험 666개 통과. 현재 대표 전환은 [13일차 계산](../../logs/day13/times.txt)을 따른다.

test_direct_drop_limit에서 앉기 출발 내림 상한과 초과 거부를 확인한다. test_standing_path_interior에서는 양 끝이 허용 거리여도 중간이 가까운 경로를 거부한다.

test_direct_from_low_seated_eye에서 낮은 앉기 여덟 건의 서기 계획 수, 이동 중 눈 거리, 끝점 거리·높이·면 각과 진입을 검사한다. [전후 비교](../../logs/day13/direct/wrist.csv)

test_standing_entry_matches_commands에서 5 ms 명령과 벡터화한 마지막 이탈 시각을 대조한다. test_day13_stand는 정적 최소 내림과 실행 여유를 분리한다.
