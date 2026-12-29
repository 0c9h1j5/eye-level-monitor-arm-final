# 명세 점검 — safety/return_route

[명세](./safety_return_route.md) · D06-4·D08 H-03 · 2026-12-23

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | order_ok | test_return_route.py | 세 자세 가운데 하나라도 50 mm 미만·값 없음·NaN, 충돌·연동 위반 1, 30 s 초과면 통과 아님. 50 mm·30 s 정각은 통과. 불리언·문자열 거리·시간·수, 음수 수, 시간 −1·0·받침 유지보다 짧음, 사전·목록·문자열 결과는 통과 아님. NumPy float16·float32·longdouble 거리·시간, int32·int64·uint64 위반 수는 통과, NumPy 불리언·NaN·무한대·배열·시간 간격형·실수 0.0 위반 수는 통과 아님 |
| 2 | select_order | test_return_route.py | 설정 차례로 계산을 맡기고 처음 통과한 순서를 고름. 그 뒤 순서는 계산하지 않음. 예외·None·잘못된 결과는 그 순서의 실패로 보고 다음 순서를 봄. 후보에 O5 없음. 따로 준 차례에 O5를 넣어도 설정 후보 밖이라 통과 아님, 허용 후보 안에서는 차례를 바꿀 수 있음 |
| 3 | has_return, Fsm._return_ok, run | test_return_route.py·test_return_gate.py·test_run.py | 통과 순서가 없으면 거짓. 앉은 사람만 통과하는 목표는 S7로 거부, 판정 예외도 거부, 판정 함수가 없으면 이전과 같고 통합 실행 기록에 "정전 복귀 확인 생략" 한 번 |

이전 여섯 순서의 규칙을 시험했다. [현행 출발각 표 세 개](../D13_outage.md)는 plan_descent가 읽는다. 실시간 사람 간격 계산은 미연결이다.
