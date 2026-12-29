# 문서 지도

[13일차 최종 결과](D13_final.md) · [정전 후속 확인](D13_outage.md) · [공개 전 검수와 재시험](D13_checks.md)

[D13 두 번째 독립 검수](D13_recheck.md) · 당시 간격 반례와 서기 후보 탐색

[D13 독립 검수 후 재평가](D13_review.md) · 230개 출발 하강, 세로 복귀, 기대기 후퇴와 서기 경계

[D13 운전 범위와 서기 기준 재평가](D13_validation.md) · 새 기준과 이전 기준의 60판 비교, 카메라·정전·걸쇠 검사

## 읽는 순서

1. [최종 사양 기준표](final_spec.md) — 모든 숫자의 기준과 남은 위험(9절)
2. [D01 문제 정의서](D01_problem.md) → [D02 팀 차터](D02_charter.md) → [D03 요구사항 명세](D03_requirements.md) — 무엇을 왜 만드는가
3. [D06-2 개념 설계](D06-2_concept.md) → [D06-3 기구 설계](D06-3_mechanism.md) → [D06-4 구동·센서·부품표](D06-4_drive_sensor_bom_plan.md) → [D01-1 외형 기준](D01-1_look_reference.md) · [CMF](cmf.md) — 어떻게 생겼고 무엇으로 움직이는가
4. [D06-1 기능 분해](D06-1_functions.md) → [D06 시스템 구조](D06_architecture.md) → [D06-5 동작 설계](D06-5_behavior.md) → [D06-6 소프트웨어 구조](D06-6_software.md) — 승인한 뒤 어떻게 움직이고, PC가 꺼지거나 정전이 나면 어떻게 하는가
5. [D07 장면 구성표](D07_scene.md) → [D04 시험 목록](D04_tests.md) → [D08 위험성 평가](D08_risk.md) → [D05 계획·위험](D05_plan.md) — 무엇을 확인했고 무엇이 남았는가
6. [D02-2 개발 환경](D02-2_env.md) → [D09 개발 기준](D09_development.md) · [D09-1 상세 WBS](D09-1_wbs.md) → [구조 대응표](D10_structure.md) → [모듈 명세](spec/) → [개발 기록](dev_log.md) — 코드를 어디서 보고 어떻게 실행하는가

## 일차별 문서

| 문서 | 내용 |
|---|---|
| [D01 문제 정의서](D01_problem.md) · [D01-1 외형 기준](D01-1_look_reference.md) | 누구의 어떤 불편을 푸는가, 외형 |
| [D02 팀 차터](D02_charter.md) · [D02-1 산출물 목록](D02-1_register.md) · [D02-2 개발 환경](D02-2_env.md) | 목표·범위, 문서 목록, 환경 |
| [D03 요구사항 명세](D03_requirements.md) | 요구 R-01~R-26와 요구를 바꾼 기록 |
| [D04 시험 목록](D04_tests.md) | 시험과 요구 추적 |
| [D05 계획·위험 목록](D05_plan.md) | 일정과 프로젝트 위험 |
| [D06 시스템 구조](D06_architecture.md) · [D06-1 기능](D06-1_functions.md) · [D06-2 개념](D06-2_concept.md) | 구조·인터페이스, 기능 분해, 개념 설계 |
| [D06-3 기구 설계](D06-3_mechanism.md) · [D06-4 구동·센서·부품표](D06-4_drive_sensor_bom_plan.md) | 관절·치수·받침, 구동·정지 감속·보조전원·BOM |
| [D06-5 동작 설계](D06-5_behavior.md) · [D06-6 소프트웨어 구조](D06-6_software.md) | 상태 기계, 프로그램 층 |
| [D07 장면 구성표](D07_scene.md) | 장면, 자세 기준각, 전환 시간표 |
| [D08 위험성 평가](D08_risk.md) · [D09 개발 기준](D09_development.md) · [D09-1 상세 WBS](D09-1_wbs.md) | 안전 위험·실측 통과 조건, 개발 절차 |
| [D10 구조 대응표](D10_structure.md) | 10일차 설계 블록과 코드 위치 |
| [D11 통합 기록](D11_integration.md) · [데모 재생](demo/README.md) | 11일차 단계 시험, 시드 0 영상과 상태·거리 기록 |
| [D12 평가](D12_eval.md) · [D12-1 결함](D12-1_defects.md) | 12일차 30판 결과와 시드별 원자료, 서기 면 오차 재현 |

## 모델·그림·코드 위치

| 무엇 | 어디 |
|---|---|
| 최종 외형 모델(STEP·매개변수·관절 표·질량) | [models/final/](../models/final/README.md) |
| 최종 렌더 / 이전 렌더·MuJoCo 그림 | `img/final/portfolio/` / [교체 전 그림](img/history/before_day13/README.md) · `img/final_v14/` |
| 장면 | `scenes/desk.xml`(시험용 회귀 장면), `scenes/desk_final.xml`(최종 외형 확인용, 최종 높이 MJCF), 통합 실행은 `src/eye_level_arm/io/sim.py`의 최소 장면 |
| 코드 | `src/eye_level_arm/`(감지·판단·행동·안전·기록·연결 층), 통합 실행 `run.py` |
| 계산 스크립트 | `scripts/`([안내](../scripts/README.md)) |
| 시험 | `tests/unit`·`fsm`·`integration`·`system` |

일차별로 찾으려면 [1~12일차 문서 안내](days.md), 문서 목록과 판은 [D02-1 산출물 목록](D02-1_register.md), 한 장으로 보려면 [한 장 요약](D06-4_summary.html)을 연다.

## 폴더

```
docs/
├─ README.md              문서 지도(이 문서)
├─ final_spec.md          최종 사양 기준표
├─ D01~D12-1 문서           일차별 산출물(번호 문서)
├─ D06-4_summary.html     한 장 요약
├─ cmf.md                 색·소재·마감 제안
├─ days.md                1~12일차 문서 안내와 설계 변화 기록
├─ D10_structure.md           설계 문서 ↔ 저장소 자리 대응표
├─ dev_log.md             개발 기록
├─ spec/                  모듈 명세와 점검표
├─ img/
│  ├─ final/              최종 외형 렌더와 장면 그림
│  ├─ final_v14/          렌더와 MuJoCo 그림(직전 형상에서 만듦)
│  ├─ generated/          스크립트가 만든 그림
│  ├─ history/            결정 이유를 보이는 이전 그림
│  ├─ manual/             손으로 만든 그림
│  └─ brand/              브랜드 색
├─ media/                 영상
└─ reference/
   ├─ final/              매개변수표, MuJoCo 확인 자료, 정전 복귀 재계산 결과
   ├─ exterior_v4/        회귀 모델(이전 외형 4차) 자료
   ├─ D06-4_history.md    이전 부품표와 설계 검토 기록
   └─ history/            각 문서의 이전 판과 값의 변천
```

모델 파일은 [models/final/](../models/final/README.md), 이전 형상 STEP은 [models/history/](../models/history/README.md)에 있다.

## 용어

| 말 | 뜻 |
|---|---|
| G-H1, Rev.4j 등 | 저장소 밖 설계 검토 판의 이름. 계산 모델(질량·관성·경로 표본)의 출처를 가리킨다 |
| 230경로 | 계산 모델 G-H1의 정전 복귀 시작 자세 240개 중 관절 범위 안 230개 |
| EOL | 사용 연한 끝(End of Life). 보조전원 용량을 수명 말기 값(초기의 70 %)으로 본다 |
| ESR | 등가 직렬 저항. 커패시터 안쪽 저항 |
| ToF | 빛이 돌아오는 시간으로 거리를 재는 센서(화면 아래 거리 센서 VL53L7CX) |
| CMF | 색·소재·마감(Color, Material, Finish) |
| 따라가기 | 맞춤 손바닥 승인 한 번으로 켜고, 자세가 바뀌면 다시 묻지 않고 화면을 옮기는 동작(R-25) |
| 수동 고정 | 주먹으로 화면을 멈추고 자세가 바뀌어도 맞춤을 묻지 않는 동작(R-26). 정상 자세의 새 손바닥으로 다시 따라간다. |
| 운전 범위 | 정상 운전에서 쓰는 관절 범위. 기구 범위보다 좁다(J3 −85°~+56.6°) |
