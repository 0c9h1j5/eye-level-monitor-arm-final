# 문서 지도

## 읽는 순서

1. [최종 사양 기준표](final_spec.md) — 모든 숫자의 기준과 남은 위험(9절)
2. [D01 문제 정의서](D01_problem.md) → [D02 팀 차터](D02_charter.md) → [D03 요구사항 명세](D03_requirements.md) — 무엇을 왜 만드는가
3. [D06-2 개념 설계](D06-2_concept.md) → [D06-3 기구 설계](D06-3_mechanism.md) → [D06-4 구동·센서·부품표](D06-4_drive_sensor_bom_plan.md) → [D01-1 외형 기준](D01-1_look_reference.md) · [CMF](cmf.md) — 어떻게 생겼고 무엇으로 움직이는가
4. [D06-1 기능 분해](D06-1_functions.md) → [D06 시스템 구조](D06_architecture.md) → [D06-5 동작 설계](D06-5_behavior.md) → [D06-6 소프트웨어 구조](D06-6_software.md) — 승인한 뒤 어떻게 움직이고, PC가 꺼지거나 정전이 나면 어떻게 하는가
5. [D07 장면 구성표](D07_scene.md) → [D04 시험 목록](D04_tests.md) → [D08 위험성 평가](D08_risk.md) → [D05 계획·위험](D05_plan.md) — 무엇을 확인했고 무엇이 남았는가
6. [D02-2 개발 환경](D02-2_env.md) → [D09 개발 기준](D09_development.md) · [D09-1 상세 WBS](D09-1_wbs.md) → [구조 대응표](structure.md) → [모듈 명세](spec/) → [개발 기록](dev_log.md) — 코드를 어디서 보고 어떻게 실행하는가

일차별로 찾으려면 [1~8일차 문서 안내](days.md), 문서 목록과 판은 [D02-1 산출물 목록](D02-1_register.md), 한 장으로 보려면 [한 장 요약](D06-4_summary.html)을 연다.

## 폴더

```
docs/
├─ README.md              문서 지도(이 문서)
├─ final_spec.md          최종 사양 기준표
├─ D01~D09 문서           일차별 산출물(번호 문서)
├─ D06-4_summary.html     한 장 요약
├─ cmf.md                 색·소재·마감 제안
├─ days.md                1~8일차 문서 안내와 설계 변화 기록
├─ structure.md           설계 문서 ↔ 저장소 자리 대응표
├─ dev_log.md             개발 기록
├─ spec/                  모듈 명세와 점검표
├─ img/
│  ├─ final/              최종 외형 Fusion 캡처와 CAD 그림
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
