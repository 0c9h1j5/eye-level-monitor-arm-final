# 명세 점검 — safety/return_route

[명세](./safety_return_route.md) · D06-4·D08 H-03 · 2026-12-23

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | order_ok | test_return_route.py | 세 자세 가운데 하나라도 50 mm 미만·값 없음·NaN, 충돌·연동 위반 1, 30 s 초과면 통과 아님. 50 mm·30 s 정각은 통과 |
| 2 | select_order | test_return_route.py | 설정 차례로 계산을 맡기고 처음 통과한 순서를 고름. 그 뒤 순서는 계산하지 않음. 예외·None은 통과 아님 |
| 3 | has_return, Fsm._return_ok | test_return_route.py·test_return_gate.py | 통과 순서가 없으면 거짓. 앉은 사람만 통과하는 목표는 S7로 거부, 판정 예외도 거부, 판정 함수가 없으면 이전과 같음 |

규칙만 시험했다. 순서별 거리·충돌·연동·시간을 내는 계산 함수는 아직 없다(미리 계산한 표가 필요한 남은 일).
