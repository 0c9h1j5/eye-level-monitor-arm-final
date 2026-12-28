# 코드 명세 — config.py

> 작성 최현준 · 개정 검토 대기
> 상태 작성 · 근거 D09

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| load_config | 설정 파일 경로 또는 생략 | TOML 사전 | D09 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| 1 | 경로가 없으면 저장소 config/arm.toml을 읽는다. | D09 | test_power.py |
| 2 | 지정한 경로에서 설정을 읽는다. | D09 | 없음 |
| 3 | `[return_order]`는 정전 복귀 후보 순서의 차례(`sequence`)와 복귀 순서가 통과해야 할 사람 자세(`postures`: 앉기·기대기·서기)를 둔다. | D06-4·D08 H-03 | test_return_route.py |

## 설정값

[arm.toml](../../config/arm.toml)

## 하지 않는 것

설계값을 코드에서 대체하지 않는다.

## 2026-12-28 변경 기준 (이전 설명보다 우선)

drive.static_limit_nm은 J1~6 사양·전류 중 작은 값이다. power.o4_stage_deg는 마지막 접근 시작각이다.
