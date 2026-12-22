# 코드 명세 — control/motion

> 작성 최현준 · 검토 최현준
> 상태 검토 · 근거 D06-5·R-03

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| time_profile | 이동 시간(s) | 시각·진행률 배열 | D06-5·R-03 |
| plan_move | 출발 관절각(rad), 눈 위치(m), 시선 방향 | MovePlan | D06-5 TR-13·D06-6 |
| joint_command | 출발·목표 관절각(rad), 경과 시간(s) | 관절 명령 배열 | D06-5 TR-13·D06-6 |
| alignment_error | 화면 중심(m)·법선, 눈 위치(m)·시선 | 거리(m), 기준선 오차(mm), 화면 면 오차(°) | D03 R-01·02·14 |
| interlock_waypoints | 출발·목표 관절각(rad), 구간 판정 함수 | 차례로 지날 자세들(마지막이 목표) 또는 None | D06-3·D06-5·D08 H-04 |
| trapezoid_duration | 출발·목표 관절각 6개(rad) | 같은 진행률로 움직이는 사다리꼴 속도의 최소 시간(s) | D06-5·R-03 |
| trapezoid_progress | 출발·목표 관절각(rad), 경과 시간(s) | 진행률 0~1 | D06-5·R-03 |
| route_duration | 출발 관절각, 차례로 지날 자세들(rad) | 구간마다 사다리꼴로 이은 전체 시간(s) | D06-5 |
| stop_velocity | 정지 시작 관절 속도(rad/s), 경과 시간(s) | 그 시각의 관절 속도 명령(rad/s) | D06-4 정지 감속·D08 H-14 |
| trapezoid_state, stop_ratio_along, stop_checked_duration | 출발·목표 관절각(rad), 정지 비율 함수 | 진행률·속도, 최대 정지 비율, (시간, 속도 비율, 최대 비율) 또는 None | D06-4 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 기본 이동 배분 5초(대표 이동, 최종 사양)를 2 ms 간격으로 나눠 진행률 0에서 1까지 단조 증가시킨다. | D06-5·R-03 | test_motion.py |
| 2 | 계획, 관절 명령, 정렬 판정은 장면에서 미리 읽은 값을 인자로 받는다. | D06-6·구조 대응표 | 없음 (빈 틀) |
| 3 | interlock_waypoints는 출발→목표 직선이 구간 판정을 지나면 (목표,)를 돌려준다. 아니면 **J4를 먼저 내리는 순서**로 바꾼다: ① 다른 관절은 두고 J4만 내림 → ② J4를 그대로 두고 나머지 관절을 목표로 → ③ J4만 목표로 올림. 내린 J4는 먼저 min(출발 J4, 목표 J4)로, 그래도 안 되면 연동 표의 가장 작은 J4 상한(0°)까지 낮춘 값으로 시도한다. 같은 자세가 이어지면 하나로 줄이고, 모든 구간이 판정을 지나지 못하면 None(계획 거부)이다. 구간 판정은 인자로 받는다(행동 층은 안전 층을 부르지 않는다). | D06-3·D06-5·D08 H-04 | test_interlock.py |
| 4 | trapezoid_duration: 관절마다 명령 속도·가속 한도(설정 `joint.cmd_speed_deg_s`·`cmd_accel_deg_s2`)를 넘지 않도록 모든 관절이 같은 진행률을 따른다. 진행률의 속도 한도는 관절별 (속도 한도 ÷ 이동각)의 최솟값, 가속 한도는 (가속 한도 ÷ 이동각)의 최솟값이다. 최고 속도에 닿기 전에 반을 지나면 삼각형(2√(1/a)), 아니면 사다리꼴(1/v + v/a)이다. 움직이는 관절이 없으면 0 s. | D06-5·R-03 | test_trapezoid.py |
| 5 | trapezoid_progress는 0에서 1까지 단조 증가하고, 시작·끝 속도가 0이며, 각 관절의 속도·가속이 한도 이하다. 시간 밖은 0과 1로 자른다. | D06-5·R-03 | test_trapezoid.py |
| 6 | route_duration은 출발→첫 자세→…→마지막 자세의 구간마다 trapezoid_duration을 더한다(구간 사이에서 멈춘다). | D06-5 | test_pose_routes.py |
| 7 | stop_velocity: 정지 감속 시간(설정 `safety.stop_decel_s`, 0.15 s) 동안 속도를 시작값에서 0까지 직선으로 줄이고 그 뒤에는 0이다. 감속 중 움직인 각도는 시작 속도 × 감속 시간 ÷ 2다. | D06-4 정지 감속·D08 H-14 | test_stop_decel.py |
| 8 | **정지 토크 검사.** stop_ratio_along은 사다리꼴 경로(`trapezoid_state`, 계획과 명령이 같은 시간 함수)를 `drive.path_check_points`(400)점으로 나눠 각 점의 관절각·속도에서 정지 비율 함수(연결 층 모델)를 불러 최댓값을 돌려준다. stop_checked_duration은 최소 시간 경로가 `drive.stop_ratio_max`(0.95)를 넘으면 속도 비율을 이진 탐색으로 줄여(시간은 1/비율, 가속은 비율²) 한도 안에 드는 가장 짧은 시간을 돌려주고, 비율 0.05에서도 안 되면 None(거부)이다. | D06-4 정지 감속 | test_path_stop.py |

## 설정값

[arm.toml](../../config/arm.toml)의 motion·cycle·interlock·joint(명령 속도·가속)·safety(정지 감속) 값을 쓴다.

## 하지 않는 것

구동 한도 추정, 책상·물건과의 충돌 판정
