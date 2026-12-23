# 코드 명세 — safety/return_route

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D03 R-10·R-19, D06-4 정전 복귀, D08 H-03

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| order_ok | ReturnCheck(순서 하나의 계산 결과) | 네 조건을 모두 지키는지 | D03 R-10·R-19 |
| select_order | evaluate(순서 이름 → ReturnCheck 또는 None), 순서 차례 | 처음 통과한 순서 이름 또는 None | D06-4 |
| has_return | evaluate | 통과하는 순서가 하나라도 있는지 | D08 H-03 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 순서 하나는 사람 세 자세(설정 `return_order.postures`: 앉기·기대기·서기) 모두에서 최소 거리가 `safety.person_gap_m`(50 mm) 이상이고, 자기·책상 충돌 0, 연동 위반 0, 받침 유지를 포함한 시간이 `power.descent_s`(30 s) 이하일 때만 통과다. 세 자세 가운데 하나라도 값이 없거나 유한하지 않으면 통과가 아니다. | D03 R-10·R-19 | test_return_route.py |
| 2 | 후보 순서는 설정 `return_order.sequence`의 차례로 하나씩 계산을 맡기고, 처음 통과한 순서를 쓴다. 통과한 뒤의 순서는 계산하지 않는다. 계산 함수가 None을 주거나 예외를 내면 그 순서는 통과가 아니다. | D06-4 | test_return_route.py |
| 3 | 통과하는 순서가 없으면 None이다. 상태 기계는 이런 목표 자세로 가는 이동을 승인하지 않는다(decision_fsm 28). | D08 H-03 | test_return_route.py·test_review3_counterexamples.py |

## 설정값

[arm.toml](../../config/arm.toml)의 `return_order`(차례·사람 자세), `safety.person_gap_m`, `power.descent_s`.

## 하지 않는 것

순서마다의 거리·충돌·연동·시간 계산 자체. 사람 거리와 충돌은 최종 외형 메시와 사람 모형 사이의 정확한 최소 거리를 0.02 s 간격으로 재야 하는데, 장면 MJCF의 팔 메시는 접촉 계산을 끈 시각용이고(`safety.clearances`도 미구현) 출발 자세 하나에 순서 최대 7가지 × 사람 3자세 × 표본 최대 1,500개를 재야 해서 보드·PC에서 실시간으로 돌리지 않는다. 계산 함수는 미리 계산해 둔 표로 채울 남은 일이다(D06-4).
