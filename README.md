# 눈높이 자동 모니터암

앉기·기대기·서기로 자세를 바꾸면 사용자 PC가 맞춤을 제안하고, 손바닥으로 승인하면 화면을 눈높이와 거리로 옮기는 6축 모니터암이다. 숙이거나 고개를 내밀면 화면은 그대로 두고 알린다. 새싹 로봇 기초 팀 프로젝트의 최종 설계 문서와 MuJoCo 시뮬레이션 코드다.

![최종 외형 모델 렌더, CMF 안 A](docs/img/final_v14/renders/v14_A_front34_4x3.png)

## 핵심 사양

값의 기준은 [최종 사양 기준표](docs/final_spec.md)다. 모든 성능·안전 수치는 계산 모델 결과이며 실측 전이다.

| 항목 | 값 |
|---|---|
| 눈–화면 거리 | 0.50~0.70 m, 기준선 오차 ±30 mm |
| 이동 시간 | 대표 이동(J1~J6 90·55·80·40·90·90°) 5 s, 승인부터 기준 진입 6 s |
| 화면 | 612 × 364 × 19 mm 일체형, 2.5 kg 이하 |
| 관절 | 6축: J1 ±170°, J2 −35~+20°, J3 −164.2~+58.5°, J4 −43~+48°, J5 ±93°, J6 ±92° |
| 팔 | J2 축 높이 168.5 mm(책상면), 긴 팔 365 mm, 짧은 팔 235 mm |
| 구동 | J2·J3 RI60 + CSF-17, J4 ILM50x08 + CSD-14, J1 AK45-36, J5 BLDC + CSF-8, J6 GIM6010-8. 5 s 이동 토크 여유 최소 17.9%(J2) |
| 설치 | 책상 뒤 걸쇠, 걸쇠 안쪽면을 책상 끝에 붙임, 책상 두께 26~53 mm |
| 정전 | 보조전원(슈퍼커패시터 4S6P 24개 후보)으로 10°/s 복귀, 화면 아랫면을 기둥 받침 패드에 얹고 단락 제동. 계산 경로 230개 최장 27.83 s, 도착 기한 30 s |
| 안전 | 중력 보상 스프링·J2·J3 유지 브레이크 없음. 정지 버튼·PC 단절 1 s 안 정지, 물건 40 mm·사람 50 mm 간격 |

## 남은 위험

| 항목 | 사실 |
|---|---|
| 서기 눈높이 | 높이 오차 82.8 mm로 허용 ±30 mm를 넘는다(약 83 mm 부족). 앉기·기대기는 합격 |
| 자세 전환 | 앉기 → 기대기 7.31 s, 앉기 → 서기 8.81 s로 승인부터 6 s를 넘는다 |
| 정전 복귀 | 30 s 기한은 계산 경로 230개 기준이다(230개 모두 STEP 메시 검사에서 충돌 없음). 230경로 밖 시작 자세는 재현 규칙으로 최장 36.04 s로 넘는다 |
| 관절 연동 | 큰 접힘의 자기 충돌은 J3 운전 상한 +56.6°(기구 +58.5°)와 J2별 J4 상한으로 막는다(구현). 책상 충돌 18건은 연동으로 막지 않아 거리 센서 판정으로 확인해야 한다 |
| 실물 | 토크·전류·보조전원·정지 시간·단락 제동·받침 지지는 모두 계산이며 실물 검증 전이다. 제작·사람 근처 실구동은 보류한다 |

자세한 목록은 [최종 사양 9절](docs/final_spec.md#9-남은-위험과-확인-항목)과 [위험성 평가](docs/D08_risk.md)에 있다.

## 일차별 문서

| 문서 | 내용 |
|---|---|
| [D01 문제 정의서](docs/D01_problem.md) · [D01-1 외형 기준](docs/D01-1_look_reference.md) | 누구의 어떤 불편을 푸는가, 외형 |
| [D02 팀 차터](docs/D02_charter.md) · [D02-1 산출물 목록](docs/D02-1_register.md) · [D02-2 개발 환경](docs/D02-2_env.md) | 목표·범위, 문서 목록, 환경 |
| [D03 요구사항 명세](docs/D03_requirements.md) | 요구 R-01~R-23 |
| [D04 시험 목록](docs/D04_tests.md) | 시험 T-01~T-28과 요구 추적 |
| [D05 계획·위험 목록](docs/D05_plan.md) | 일정과 프로젝트 위험 |
| [D06 시스템 구조](docs/D06_architecture.md) · [D06-1 기능](docs/D06-1_functions.md) · [D06-2 개념](docs/D06-2_concept.md) | 구조·인터페이스, 기능 분해, 개념 설계 |
| [D06-3 기구 설계](docs/D06-3_mechanism.md) · [D06-4 구동·센서·부품표](docs/D06-4_drive_sensor_bom_plan.md) | 관절·치수·받침, 구동·보조전원·BOM |
| [D06-5 동작 설계](docs/D06-5_behavior.md) · [D06-6 소프트웨어 구조](docs/D06-6_software.md) | 상태 기계, 프로그램 층 |
| [D07 장면 구성표](docs/D07_scene.md) | MuJoCo 장면, 자세·충돌·전환 시간 확인 |
| [D08 위험성 평가](docs/D08_risk.md) · [D09 개발 기준](docs/D09_development.md) | 안전 위험·실측 통과 조건, 개발 절차 |

[최종 사양 기준표](docs/final_spec.md) · [CMF 제안](docs/cmf.md) · [1~8일차 문서 안내](docs/days.md) · [문서 지도](docs/README.md) · [한 장 요약](docs/D06-4_summary.html)

## 모델·그림·코드 위치

| 무엇 | 어디 |
|---|---|
| 최종 외형 모델(STEP·매개변수·관절 표) | [models/final/](models/final/README.md) |
| 렌더·MuJoCo 그림, Fusion 캡처 | `docs/img/final_v14/`, `docs/img/final/` |
| 시뮬레이션 장면 | `scenes/desk.xml`(시험용 회귀 장면), `scenes/desk_final.xml`(최종 외형 확인용, MJCF [models/final/monitor_arm.xml](models/final/monitor_arm.xml)) |
| 판단·안전 코드 | `src/eye_level_arm/`(감지·판단·행동·안전·기록·연결 층) |
| 설정값 | [config/arm.toml](config/arm.toml) |
| 계산 스크립트 | `scripts/`(도달 추정, 정전 복귀 경로·보조전원 검산 등) |
| 시험 | `tests/unit`·`fsm`·`integration` |

## 실행

```sh
uv sync
uv run pytest -q
uv run python scripts/check_links.py
uv run python scripts/check_return_paths.py   # 정전 복귀 230경로와 보조전원 검산
```

[실행 환경](docs/D02-2_env.md) · [구조 대응표](docs/structure.md) · [작업 규칙](CONTRIBUTING.md)

시험은 판단·안전 논리의 회귀 시험이며 제품 검증이 아니다. 시험이 쓰는 회귀 장면의 팔은 이전 외형이다. 최종 외형 확인 장면은 최종 형상(쉬는 자세 J4 0°)에서 만들었다. 렌더·MuJoCo 그림은 받침 패드와 J2 끝 멈춤이 들어가기 직전 형상에서 만든 것이며(쉬는 자세 그림은 J4 −43°) 최종 형상으로 다시 만드는 중이다.
