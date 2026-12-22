# 코드 명세 — logging/judge

> 작성 최현준 · 검토 최현준
> 상태 검토 · 근거 D03·R-01~03·08·10

## 함수

| 함수·자료형 | 입력 | 출력 | 근거 |
|---|---|---|---|
| judge_episode | 거리(m), 오차(mm), 시간(s), 충돌·간격·중단 | success, fail, safety_stop | D03·R-01~03·08·10 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 충돌·간격 위반을 먼저 판정하고 6초 경계(설정 `alignment.deadline_s`)를 포함한다. | D03·R-01~03·08·10 | test_judge.py |
| 2 | first_stable_entry는 기준 안 여부 시계열에서 처음 들어와 1 s 계속 기준 안인 구간의 들어온 시각을 돌려준다(R-03 "최초 진입"). 없으면 None. | D03 R-03 | test_run.py |

## 설정값

[arm.toml](../../config/arm.toml)의 alignment 값을 쓴다.

## 하지 않는 것

직접 간격 측정
