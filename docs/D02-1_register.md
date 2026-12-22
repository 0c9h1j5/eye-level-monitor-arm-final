# D02-1 산출물 목록

D02-1 · 산출물 목록 · 1일차 · 작성 최현준(PM) · 검토 독립 교차 검토 · 상태 승인 · v4.0 · 2026-12-22

과정 안내 6장 양식대로 산출물마다 실무 명칭·스테이지·작성·검토·상태·버전·관련 요구사항을 함께 관리한다. 상태는 작성 → 검토 → 승인 순서다. 모든 문서 맨 위에는 같은 머리말(문서 · 이름 · 일차 · 작성 · 검토 · 상태 · 판 · 날짜)을 붙인다. 일차별 안내와 문서의 대응은 [1~8일차 문서 안내](days.md)에 있다. 안전·개발 검토 조건(이전 D08-D09 검토안)은 [D09](D09_development.md#안전개발-검토-조건)에 합쳤다.

| ID | 산출물 | 실무 명칭 | 일차 | 스테이지 | 작성 | 검토 | 상태 | 버전 | 관련 요구사항 |
|---|---|---|---|---|---|---|---|---|---|
| D01 | [문제 정의서](D01_problem.md) | Problem Statement | 2 | 01 | PM | 독립 교차 검토 | 승인 | v4.3 | R-01~R-06, R-13 |
| D01-1 | [외형 기준](D01-1_look_reference.md) | Industrial Design Reference | 2 | 01 | 기구 | 독립 디자인 검토 | 검토 | v2.4 | R-15 |
| D02 | [팀 차터](D02_charter.md) | Project Charter | 1 | 01 | PM | 독립 교차 검토 | 승인 | v4.1 | — |
| D02-1 | [산출물 목록](D02-1_register.md) | Deliverable Register | 1 | 01 | PM | 독립 교차 검토 | 승인 | v4.0 | — |
| D02-2 | [개발 환경 명세](D02-2_env.md) | Development Environment | 1·5 | 01·03 | 개발 | 독립 교차 검토 | 승인 | v2.1 | — |
| D03 | [요구사항 명세](D03_requirements.md) | PRD / SRS | 3 | 02 | PM | QA | 승인 | v3.7 | R-01~R-23 |
| D04 | [시험 목록 · 요구사항 추적](D04_tests.md) | Traceability Matrix | 3 | 02 | QA | PM | 승인 | v3.6 | R-01~R-23(T-01~T-28) |
| D05 | [계획 · 위험 목록](D05_plan.md) | Project Plan / Risk Register | 8 | 02 | PM | 독립 교차 검토 | 검토 | v3.6 | — |
| D06 | [시스템 구조 · 인터페이스](D06_architecture.md) | System Architecture / ICD | 4 | 03 | 시뮬레이션 | 개발·QA | 승인 | v2.6 | R-08~R-23 |
| D06-1 | [기능 분해](D06-1_functions.md) | Functional Decomposition | 5 | 03 | PM | QA | 승인 | v2.3 | R-01~R-23 |
| D06-2 | [개념 설계](D06-2_concept.md) | Concept Design | 5 | 03 | PM | 독립 교차 검토 | 승인 | v2.3 | R-15, R-19 |
| D06-3 | [기구 설계](D06-3_mechanism.md) | Mechanical Design | 6 | 03 | 기구 | 독립 디자인 검토 | 검토 | v2.7 | R-01, R-02, R-15 |
| D06-4 | [구동·센서·부품표](D06-4_drive_sensor_bom_plan.md) | Drive·Electrical / Sensor Design, BOM | 7 | 03 | 구동 | 독립 교차 검토 | 검토 | v3.8 | R-03, R-15, R-19, R-23 |
| D06-5 | [동작 설계](D06-5_behavior.md) | Behavior Design (State Machine) | 8 | 03 | 개발 | QA | 승인 | v3.7 | R-03~R-23 |
| D06-6 | [소프트웨어 구조](D06-6_software.md) | Software Architecture | 9 | 03 | 개발 | QA | 승인 | v2.1 | — |
| D07 | [장면 구성표](D07_scene.md) | Simulation Scene | 4·6 | 03 | 시뮬레이션 | PM | 검토 | v2.8 | R-01, R-08, R-10 |
| D08 | [안전 개념 · 위험성 평가](D08_risk.md) | Safety Concept / Risk Assessment | 4·8 | 03 | QA | 독립 교차 검토 | 검토 | v3.10 | R-08~R-23 |
| D09 | [구조 설계와 개발 기준](D09_development.md) | Development Baseline | 9 | 03 | 개발 | QA | 승인 | v1.1 | — |
| D09-1 | [상세 WBS와 개발 기준](D09-1_wbs.md) | WBS · Development Baseline | 9 | 03 | PM | 확인 필요 | 작성 | v1.4 | — |
| — | [최종 사양 기준표](final_spec.md) | Specification Baseline | 1~8 공통 | 03 | PM | 독립 교차 검토 | 검토 | v2.9 | 전체 |
| — | [CMF](cmf.md) | Color·Material·Finish | 5·6·7 | 03 | 기구 | 독립 디자인 검토 | 검토 | v3.4 | R-15 |

[DH 계산 이력](reference/history/D06-3_dh_v3_history.md) · [구조 대응표](structure.md) · [개발 기록](dev_log.md) · [한 장 요약](D06-4_summary.html)

## 변경 이력

- v4.0 (2026-12-22) 독립 검수 반영(정지 감속 150 ms, 사다리꼴 전환, 자세 기준각, 최종 외형 토크, 받침 안 배치, 거리 센서 빈틈)에 따라 D01·D01-1·D03·D04·D05·D06·D06-2·D06-3·D06-4·D06-5·D07·D08·D09-1·최종 사양 기준표의 판을 올렸다.
- v3.9 (2026-12-22) 받침 높이 확정에 따라 D01·D01-1·D03·D04·D05·D06·D06-3·D06-4·D06-5·D07·D08·CMF·최종 사양 기준표의 판을 올렸다.
- v3.8 (2026-12-22) 받침 스피커 추가에 따라 D03·D04·D06-1·D06-3·D06-4·D06-5·D06·D08·D09-1·CMF·최종 사양 기준표의 판을 올렸다.
- v3.7 (2026-12-22) 받침 앞 카메라 추가에 따라 D03·D05·D06-1·D06-4·D06-5·D06·D07·D08·D09-1·CMF·최종 사양 기준표의 판을 올렸다.
- v3.6 (2026-12-22) 거리 센서 2개 변경과 조임 손잡이 육각 홈 반영에 따라 D06·D06-3·D06-4·D07·D08·CMF·최종 사양 기준표의 판을 올렸다.
- v3.5 (2026-12-22) D09-1 상세 WBS를 등록하고 D06-6(모듈 표)·D08(H-14)·D09·1~8일차 안내의 판을 올렸다.
- v3.4 (2026-12-22) 정지 입력 정리에 따라 D01·D02·D03·D04·D06·D06-1·D06-4·D06-5·D07·D08·최종 사양 기준표의 판을 올렸다.
- v3.3 (2026-12-22) 최종 색·걸쇠·모니터 뒷면 반영에 따라 CMF(v3.0, 상태 검토)·D01-1·D03·D04·D05·D06-2·D06-3·D06-4·D07·D08·최종 사양 기준표의 판을 올렸다.
- v3.2 (2026-12-22) 관절 연동 확정·구현에 따라 D01-1·D04·D05·D06-3·D06-5·D07·D08·최종 사양 기준표의 판을 올렸다.
- v3.1 (2026-12-22) 최종 재검증 결과 반영에 따라 D02-2·D03·D05·D06-3·D06-4·D06-5·D07·D08·최종 사양 기준표의 판을 올렸다.
- v3.0 (2026-12-22) 문서 정리: 작업 판 이름과 값의 변천을 본문에서 빼고 최종 값과 [최종 사양 기준표](final_spec.md) 링크로 맞췄다.
- 이전 판과 바뀐 기록은 [기록](reference/history/D02-1_register_history.md)에 있다.
