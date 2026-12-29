# 코드 명세 — safety/scene_gap

근거 D03·D07·D10. 최종 책상 장면을 표본으로 확인한다.

| 함수 | 입력 | 출력 | 시험 |
|---|---|---|---|
| scene | 키 비율 | MuJoCo 모델·상태, 가동부와 대상 번호 | test_leg_anchor |
| nearest | 모델·상태, 두 형상 목록 | 최소 거리(m), 형상 이름 쌍 | test_leg_anchor |
| yaw_path_clear | 관절점과 시간, 두 간격(m) | 세 고정 자세에서 표본 통과 여부 | 단독 시험 없음. plan_descent 호출부 대조 |
| align_legs | 모델·상태 | 골반에서 넓적다리, 무릎에서 정강이로 연결 | test_leg_anchor |

## 예외와 범위

안전 층이 직접 MuJoCo와 scenes/desk_final.xml을 읽는다. STEP 영점 외접 상자(mm), 5 m 거리 탐색, 50 ms·0.25° 표본 상한은 모듈 내부 값이다. control.motion에서 표 밖 J1 회전 경로를 거를 때 yaw_path_clear를 부르고, 그 안에서 control.motion.trapezoid_state를 지연 가져온다. 실행 중 사람 감시나 연속 충돌 증명이 아니다. scripts/eval_gap.py는 0.1초 기록을 보간한 뒤 어깨와 눈 위치를 맞추고 다리를 연결한다. 발의 바닥 접촉은 강제하지 않는다.
