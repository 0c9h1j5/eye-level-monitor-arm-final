# 코드 명세 — logging/logger.py

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D06-5(상태가 바뀔 때), D06 인터페이스 ⑧, R-07, D04 U-15

아직 빈 틀이다(`NotImplementedError`).

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| `log_event(path, t, event)` | 쓸 파일 경로, 시각(s), 이벤트 내용(dict) | JSON 한 줄 | D06-5(상태가 바뀔 때) |
| `write_result(path, row)` | 쓸 파일 경로, 시험 값(dict) | `logs/results.csv` 한 줄 | R-07, D06 ⑧ |

## 규칙

| 번호 | 코드가 지킬 것 | 테스트 |
|---|---|---|
| R1 | `log_event`를 한 번 부르면 JSON 한 줄을 쓴다 | 없음 (D04 U-15 계획만 있음) |
| R2 | `write_result`를 한 번 부르면 한 줄을 쓴다 | 없음 (D04 U-15) |

문서 틈: JSON 키 이름과 CSV 열·순서, 헤더를 쓸지는 설계 문서에 정해져 있지 않다.

## 설정값

- 파일 경로는 인자로 받는다. 결과 파일은 `logs/results.csv`(D06 ⑧)다. 값(거리 m·오차 mm·시간 s)은 호출자가 준다.

## 하지 않는 것

- 성공·실패를 가르지 않는다(`logging/judge.py`의 `judge_episode`).
- 상태가 바뀌었는지 스스로 감지하지 않는다. 부르는 쪽(상태 기계)이 바뀔 때 부른다.
