# D02-1 산출물 목록

D02-1 · 산출물 목록 · 1일차 · 작성 최현준(PM) · 검토 독립 교차 검토 · 상태 승인 · v2.8 · 2026-12-22

과정 안내 6장 양식대로 산출물마다 실무 명칭·스테이지·작성·검토·상태·버전·관련 요구사항을 함께 관리한다. 상태는 작성 → 검토 → 승인 순서다. 모든 문서 맨 위에는 같은 머리말(문서 · 이름 · 일차 · 작성 · 검토 · 상태 · 판 · 날짜)을 붙인다. 일차별 안내와 문서의 대응은 [1~8일차 문서 안내](days.md)에 있다.

| ID | 산출물 | 실무 명칭 | 일차 | 스테이지 | 작성 | 검토 | 상태 | 버전 | 관련 요구사항 |
|---|---|---|---|---|---|---|---|---|---|
| D01 | [문제 정의서](D01_problem.md) | Problem Statement | 2 | 01 | PM | 독립 교차 검토 | 승인 | v3.4 | R-01~R-06, R-13 |
| D01-1 | [외형 기준](D01-1_look_reference.md) | Industrial Design Reference | 2 | 01 | 기구 | 독립 디자인 검토 | 검토 | v1.3 | R-15 |
| D02 | [팀 차터](D02_charter.md) | Project Charter | 1 | 01 | PM | 독립 교차 검토 | 승인 | v3.3 | — |
| D02-1 | [산출물 목록](D02-1_register.md) | Deliverable Register | 1 | 01 | PM | 독립 교차 검토 | 승인 | v2.8 | — |
| D02-2 | [개발 환경 명세](D02-2_env.md) | Development Environment | 1·5 | 01·03 | 개발 | 독립 교차 검토 | 승인 | v1.2 | — |
| D03 | [요구사항 명세](D03_requirements.md) | PRD / SRS | 3 | 02 | PM | QA | 승인 | v2.6 | R-01~R-23 |
| D04 | [시험 목록 · 요구사항 추적](D04_tests.md) | Traceability Matrix | 3 | 02 | QA | PM | 승인 | v2.7 | R-01~R-23(T-01~T-28) |
| D05 | [계획 · 위험 목록](D05_plan.md) | Project Plan / Risk Register | 8 | 02 | PM | 독립 교차 검토 | 검토 | v2.5 | — |
| D06 | [시스템 구조 · 인터페이스](D06_architecture.md) | System Architecture / ICD | 4 | 03 | 시뮬레이션 | 개발·QA | 승인 | v1.4 | R-08~R-23 |
| D06-1 | [기능 분해](D06-1_functions.md) | Functional Decomposition | 5 | 03 | PM | QA | 승인 | v1.0 | R-01~R-23 |
| D06-2 | [개념 설계](D06-2_concept.md) | Concept Design | 5 | 03 | PM | 독립 교차 검토 | 승인 | v1.1 | R-15, R-19 |
| D06-3 | [기구 설계](D06-3_mechanism.md) | Mechanical Design | 6 | 03 | 기구 | 독립 디자인 검토 | 검토 | v1.4 | R-01, R-02, R-15 |
| D06-4 | [구동·센서·부품표](D06-4_drive_sensor_bom_plan.md) | Drive·Electrical / Sensor Design, BOM | 7 | 03 | 구동 | 독립 교차 검토 | 검토 | v2.7 | R-03, R-15, R-19, R-23 |
| D06-5 | [동작 설계](D06-5_behavior.md) | Behavior Design (State Machine) | 8 | 03 | 개발 | QA | 승인 | v2.5 | R-03~R-23 |
| D06-6 | [소프트웨어 구조](D06-6_software.md) | Software Architecture | 9 | 03 | 개발 | QA | 승인 | v1.17 | — |
| D07 | [장면 구성표](D07_scene.md) | Simulation Scene | 4·6 | 03 | 시뮬레이션 | PM | 검토 | v1.4 | R-01, R-08, R-10 |
| D08 | [안전 개념 · 위험성 평가](D08_risk.md) | Safety Concept / Risk Assessment | 4·8 | 03 | QA | 독립 교차 검토 | 검토 | v2.6 | R-08~R-23 |
| D08-D09 | [안전·개발 검토안](D08-D09_proposal.md) | Design Review Proposal | 9 | 03 | QA | 개발 | 검토 | v1.2 | R-18, R-19, R-21 |
| D09 | [구조 설계와 개발 기준](D09_development.md) | Development Baseline | 9 | 03 | 개발 | QA | 승인 | v0.7 | — |
| — | [최종 사양 기준표](final_spec.md) | Specification Baseline | 1~8 공통 | 03 | PM | 독립 교차 검토 | 검토 | v1.7 | 전체 |
| — | [CMF 제안](cmf.md) | Color·Material·Finish | 5·6·7 | 03 | 기구 | 독립 디자인 검토 | 작성 | v1.2 | R-15 |

[DH 계산 이력 v1.0](D06-3_dh_v3_history.md) · [구조 대응표](structure.md) · [개발 기록](dev_log.md) · [한 장 요약](D06-4_summary.html)

[이전 판과 검토 기록](reference/history/D02-1_register_history.md)

## 바뀐 기록

- v2.8 (2026-12-22) v14r 쉬는 자세 반영에 따른 D01-1·D03·D04·D05·D06·D06-3·D06-4·D06-5·D07·D08·최종 사양 판 번호를 맞췄다.
- v2.7 (2026-12-22) 정전 복귀 재시간화·걸쇠 안쪽면 설치 반영에 따른 D01·D03·D04·D05·D06-3·D06-4·D06-5·D07·D08·최종 사양 판 번호를 맞췄다.
- v2.6 (2026-12-22) v14 렌더·MuJoCo 반영에 따른 D01·D01-1·D03·D04·D05·D06-3·D06-4·D07·D08·최종 사양·CMF 판 번호를 맞췄다.
- v2.5 (2026-12-22) 저장소 주소 변경에 따른 D02·D02-2 판 번호를 맞췄다.
- v2.4 (2026-12-22) 각 문서 머리말의 판 번호와 목록을 맞췄다.
- v2.3 (2026-12-22) 3차 검토 반영 판 번호.
- v2.2 (2026-12-22) 2차 검토 반영 판으로 문서 판 번호를 올리고 D04의 관련 요구를 R 번호로 적었다.
- v2.1 (2026-12-22) 독립 교차 검토 반영 판으로 문서 판 번호를 올렸다.
- v2.0 (2026-12-21) 과정 안내 양식(실무 명칭·스테이지·작성·검토·상태·버전·관련 요구사항)으로 다시 쓰고 최종안 문서의 판을 올렸다. 최종 사양 기준표와 CMF 제안을 추가했다.
- v1.19 (2026-12-17) 산출물 목록에 12월 17일 설계 기준을 반영하고 이전 판을 분리했다.
