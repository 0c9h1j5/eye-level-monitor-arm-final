# 문서 지도 — 눈높이 자동 모니터암

번호 문서는 제출 산출물이다. 파일 이름과 위치(`docs/` 바로 아래)는 바꾸지 않는다.

| 문서 | 한 줄 설명 |
|---|---|
| [D01 문제 정의서](D01_problem.md) | 풀 문제와 사용자 흐름 |
| [D01-1 외형 참고](D01-1_look_reference.md) | 외형 전용 모델을 만든 참고와 방식 |
| [D02 팀 차터](D02_charter.md) | 팀 약속과 범위 |
| [D02-1 산출물 목록](D02-1_register.md) | 산출물마다 판 번호와 바뀐 기록 |
| [D02-2 개발 환경 명세](D02-2_env.md) | 운영체제·Python·MuJoCo 버전과 확인 방법 |
| [D03 요구사항 명세](D03_requirements.md) | 요구 R-01~R-21 (다음 단계 백로그는 이 문서 맨 아래) |
| [D04 시험 목록](D04_tests.md) | 시험 U·S·I·T·C와 요구 추적표 |
| [D05 계획·WBS·위험 목록](D05_plan.md) | 일정과 작업표 |
| [D06 시스템 구조](D06_architecture.md) | 블록도와 인터페이스 표 |
| [D06-1 기능 분해서](D06-1_functions.md) | 기능을 나눈 표 |
| [D06-2 개념 설계서](D06-2_concept.md) | 개념 후보 비교 |
| [D06-3 기구 설계서](D06-3_mechanism.md) | 외형 4차 치수와 DH 표·정기구학 (확인: `uv run --frozen python scripts/check_fk_dh.py`) |
| [D06-3 이력](D06-3_dh_v3_history.md) | v3 DH 표의 이력 |
| [D06-4 구동·센서·BOM 설계서](D06-4_drive_sensor_bom_plan.md) | 구동기·센서·부품 목록. 한 장 요약 [D06-4_summary.html](D06-4_summary.html) |
| [D06-5 동작 설계서](D06-5_behavior.md) | 상태 기계와 전이표 TR-01~63 |
| [D06-6 소프트웨어 구조서](D06-6_software.md) | 모듈 표와 실행 순서 |
| [D07 장면 구성표](D07_scene.md) | 장면 요소와 그림 |
| [D08 안전 개념](D08_risk.md) | 위험 목록과 막는 동작 |
| [D08-D09 제안 이력](D08-D09_proposal.md) | 9일차 제안 문서의 이력 |
| [D09 구조 설계와 개발 기준](D09_development.md) | 개발 기준과 판정값 |
| [구조 대응표](structure.md) | 설계 문서의 블록·숫자·시험이 저장소 어디로 가는지 정한 표와 폴더 트리 |
| [개발 기록](dev_log.md) | 10일차에 한 작업과 시험 전후 결과 |

## 모듈 명세 (`spec/`)

| 문서 | 한 줄 설명 |
|---|---|
| [spec/_template.md](spec/_template.md) | 코드 명세 양식 |
| [spec/perception_posture.md](spec/perception_posture.md) | 자세 판단·숙이기 감지기 명세 |
| [spec/control_target.md](spec/control_target.md) | 화면 목표 명세 |
| [spec/control_ik.md](spec/control_ik.md) | 역기구학 명세 |
| [spec/safety_safety.md](spec/safety_safety.md) | 안전 감시 명세 (`encoder_fault` 중심) |
| [spec/control_install.md](spec/control_install.md) | 설치·균형 명세 (`balance_advice` 중심) |
| [spec/decision_fsm.md](spec/decision_fsm.md) | 상태 기계 명세와 [점검표](spec/decision_fsm_check.md) |
| [spec/logging_logger.md](spec/logging_logger.md) | 기록 명세 |

## 참고 문서 (`reference/`)

| 문서 | 한 줄 설명 |
|---|---|
| [reference/exterior_v4_alignment.md](reference/exterior_v4_alignment.md) | 외형 4차 값 대조표(옛 v3 → 4차, 계산 결과·미검증)와 열린 결정 |
| [reference/exterior_v4/](reference/exterior_v4/report.md) | 외형 4차 원본 계산 결과 복사본(report·torque·torque2·torque3·safety 등) |

## 설치·초기 세팅과 안전 대책

설치·초기 세팅 9단계(2026-12-14 승인 A안, D01 To-Be·D06-5): 배송·개봉 → 책상 고정·외장 어댑터 전원 연결(빈 팔이 장착 위치로 천천히 이동 뒤 브레이크 고정) → 모니터 원터치 체결(2중 잠금) → 센서·PC 연결(VESA 판 단자 → 짧은 USB-C → 암 → USB 하나) → 초기 세팅(부하 읽기·가스 스프링 장력 나사) → 자리에 앉기 → 기본 자세 등록 → 손바닥 신호 연습 → 첫 맞춤·평소 사용. 이전 순서(전원 → 모니터 달기 → 나사 균형)는 대체했다. 잠금 감지 접점은 R-20으로 요구했으나 센서·잠금 강도는 미검증, 무게 읽기 정확도는 미충족. 안전 대책(2026-12-15): 잠금 미확인 이동 금지·이동 중 정지(R-20), 제어 루프 watchdog 논리(R-21, 하드웨어 차단은 미검증), J2 소프트 한계 적용(2026-12-15, `scripts/check_j2_soft_limit.py`: 이동 목표·경로 8개 모두 한계 안이라 적용했고 숙이기·고개 내밀기는 이동 목표가 아닌 참고점이다).

## 설계 전제

설계 전제(2026-12-14 결정, 2026-12-15 승인): 뒷벽이 없는 책상이 전제이고 벽 설치 옵션·R-09는 삭제했다(번호 유지). 설치 주의: 책상 뒤 가장자리 뒤로 팔이 최대 252 mm 나오므로 그만큼 비워 둔다(R-16). J2 토크는 상용 가스 스프링 2개 + 약 90% 보상 + 정지 1.0 s(D06-3, 부품 규격·가격은 확인 전 추정).

## 범위

이번 범위는 첫 프로젝트 4주에 맞춘 MVP다. 줄이기 전 판은 태그 `full-scope-day3`, 브랜치 `day4-scene-full`에 있다.

판정 시험은 `tests/` 아래에 있고 `uv run pytest -q`로 돌린다.

## 폴더 설명

| 폴더 | 들어갈 것 |
|---|---|
| `docs/` | 산출물 문서 D번호_이름.md(D01_problem.md, D02_charter.md …), 그림 `img/`, 데모 영상 `media/` |
| `scenes/` | MuJoCo 장면 XML (4일차 장면 v0) |
| `models/` | 모니터암 모델. 기준은 외형 4차 `monitor_arm_v4.xml`(구동·균형 스프링·센서 포함), 대조용 외형 전용 모델 `monitor_arm_exterior_v4.xml`·`torque_exterior_v4.xml`, 확정 자세·경유·후퇴 `exterior_v4/overrides.json`. v1·v2·v3은 4차 이전 이력 |
| `scripts/` | 확인 코드: check_scene.py(장면), check_reach.py(닿는지), check_basecam.py(받침 카메라 시야·ToF), check_torque.py(구동 토크·70% 규칙, 다섯 자세), check_torque_paths.py(전환 경로 전체 토크·정지 시간), check_gas_spring.py(J2·J3 상용 가스 스프링 보상 설계·70% 규칙 재계산, 2026-12-14), check_clamp.py(클램프 당김력·넘어짐 여유, 이 저장소 질량 기준), check_paths.py(전환 간격·일찍 감지), recline_leave.py(기대기에서 떠나는 순서), make_keyframes.py(keyframe 생성), check_webcam.py(옛 웹캠 시야, 4차 장면에는 없음), plot_reach.py·render_scene.py(그림), demo_motion.py(데모), v2_candidates.py(v2 후보 비교). 그림을 만드는 스크립트 표는 `scripts/README.md` |
| `src/` | 로봇 프로그램 (04 스테이지부터) |
| `tests/` | 시험 (3일차 판정 시험부터, 7일차 test_torque.py·test_scene_sensors.py) |
| `logs/` | 실행 기록, 구현 요청 기록 |

## 환경 맞추기

```bash
git clone https://github.com/0c9h1j5/eye-level-monitor-arm.git
cd eye-level-monitor-arm
uv sync
# 장면 열기 (맥은 python 대신 mjpython)
uv run mjpython -m mujoco.viewer --mjcf=scenes/desk.xml
```
