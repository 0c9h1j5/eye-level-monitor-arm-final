# 코드 명세 — logging/judge

> 작성 최현준 · 검토 최현준
> 상태 검토 · 근거 D03·R-01~03·08·10

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| alignment_checks | 거리(m), 기준선 오차(mm) | R-01, R-02 각각의 통과 여부 | D03 |
| within_deadline | 최초 진입 시간(s) | 0 이상 6초 이하 | D03 R-03 |
| judge_episode | 거리(m), 오차(mm), 시간(s), 충돌·간격·중단 | success, fail, safety_stop | D03·R-01~03·08·10 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 충돌·간격 위반을 먼저 판정하고 6초 경계(설정 `alignment.deadline_s`)를 포함한다. | D03·R-01~03·08·10 | test_judge.py |
| 2 | first_stable_entry는 기준 안 여부 시계열에서 처음 들어와 1 s 계속 기준 안인 구간의 들어온 시각을 돌려준다(R-03 "최초 진입"). 없으면 None. | D03 R-03 | test_run.py |

`run.score`와 `judge_episode`는 위 두 함수를 공유한다. 통합 대본은 충돌 수와 간격 위반을 측정하지 않아 전체 안전 판정을 생략한다. 쉬기 출발 시간은 참고로 남기고 기록 모순과 1초 유지는 별도로 검사한다. 경계 대조 시험은 `test_score_matches_episode_alignment_boundaries`다.

## 설정값

[arm.toml](../../config/arm.toml)의 alignment 값을 쓴다.

## 하지 않는 것

직접 간격 측정

## 13일차 결정 및 검증

서기 높이 오차는 눈 대비 원래 오차에 선택한 내림값을 더한 값이다. ±30 mm, 6초, 1초 유지, ±10°는 유지한다. [계산과 재현](../D13_validation.md)
