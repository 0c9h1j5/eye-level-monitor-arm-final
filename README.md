# 눈높이 자동 모니터암

자세가 바뀌어도 화면이 눈높이·거리를 스스로 맞추는 것을 MuJoCo로 입증한다.

새싹 로보틱스 SW 운영 팀프로젝트 저장소다.

- [D09 구조 설계와 개발 기준](docs/D09_development.md)
- D02-1 산출물 목록: [docs/D02-1_register.md](docs/D02-1_register.md)
- D02 팀 차터: [docs/D02_charter.md](docs/D02_charter.md)
- D02-2 개발 환경 명세: [docs/D02-2_env.md](docs/D02-2_env.md)
- D01 문제 정의서: [docs/D01_problem.md](docs/D01_problem.md)
- D03 요구사항 명세: [docs/D03_requirements.md](docs/D03_requirements.md)
- D07 장면 구성표: [docs/D07_scene.md](docs/D07_scene.md)
- D06 시스템 구조 · D08 안전 개념: [docs/D06_architecture.md](docs/D06_architecture.md)
- D06-1 기능 분해서(5일차): [docs/D06-1_functions.md](docs/D06-1_functions.md)
- D06-2 개념 설계서(5일차): [docs/D06-2_concept.md](docs/D06-2_concept.md)
- D06-3 기구 설계서(6일차, 2026-12-16 확정 사양 반영): [docs/D06-3_mechanism.md](docs/D06-3_mechanism.md)
- [외형 4차 DH 표와 정기구학](docs/D06-3_mechanism.md#dh-파라미터와-정기구학) 확인(현행 저장소 모델 기준): `uv run --frozen python scripts/check_fk_dh.py`
- 외형 4차 값 대조표(옛 v3 → 4차 이력·현행 모델 대조, 계산 결과·미검증): [docs/reference/exterior_v4_alignment.md](docs/reference/exterior_v4_alignment.md)
- 확정 사양 요약(2026-12-16, 계산 모델 기준·실물 검증 전):
  - **모니터·형태**: 일체형 24인치 경량급(2.8~3.3 kg 추정, 4 kg 초과 시 J3·J5 부족 → R-15 개정), C 1단 받침(365×170×100 mm)·케이블 숨김, 뒷벽 없는 책상 전제(R-09 삭제).
  - **구동·관절 한계**: 브레이크·스프링 없는 E110 관절 직결(J1 eRob70I, J2 eRob110I, J3 eRob90I, J4·J5 RMD-X4, J6 AK45). 관절 한계는 J2 −74°~+10°(−60°보다 뒤면 J3 ≥ 35° 소프트 조건, 뒤 멈춤 −76°, 앞 +75°는 정전 내려앉기 전용), J5 −100°~+11°(J3 > 105°이면 J5 위 한계 하향 소프트 조건, 앉기 실제 J5는 0° 이하라 자세 유지). 이전 J2 중력 보상 검토(가스 스프링 2개안 이상화 67%·실부품 113%, 혼합안 71%·외형 4차 미수납)는 D06-3 검토 기록으로 남긴다.
  - **동작·전원·정전**: 반응 4초 안(R-03), 최대 240 W(48 V 어댑터) + 예비 전원(예비 배터리/슈퍼커패시터 팩), 받침 내장 PC(필요 없으면 PC 프로그램). 정전 시 브레이크 없이 예비 전원으로 8초 동안 휴식 자세까지 천천히 내려앉는다(약 14회 분량, R-19). 예비 전원까지 끊기면 최대 약 2.61 m/s로 떨어지는 위험을 잔여 위험으로 받아들인다(D08).
  - **감지·센서**: 장애물 피하기, 부딪히면 정지, 관절 힘 센서로 밀기·당기기 감지. 위쪽 베젤 HDR + 3D 깊이 카메라(얼굴·자세), 받침 윗면 앞 모서리 카메라 2대(책상 위 물건), 모니터 아래 거리 센서 4개(VL53L1X급 가정).
  - **설치(R-16)**: 일체형 출하 장착이라 VESA 체결·무게 입력·장력 나사·브레이크 해제 단계가 없다. 받침 클램프 고정 → 책상 뒤 공간 확인(C 1단 이동 경로 최대 185 mm, 이전 4차 참고치 252 mm) → 48 V 어댑터 연결 → 전원 켜기·자기 점검·예비 전원 충전 후 휴식 자세 대기 → 기본 자세 등록 및 손바닥 첫 맞춤.
  - **저장소 모델·코드 상태**: 이 저장소의 MuJoCo 모델(`models/monitor_arm_v4.xml`)·스크립트·시험은 아직 이전 외형 4차(27인치 2~7 kg·스텝모터·브레이크·5.0초·J2 ±59.49°·J5 +14.5°) 기준이다. 새 확정 사양은 문서에 먼저 반영했고 모델·코드·시험은 추후 갱신한다.
- D06-4 구동·센서·BOM 설계서(7일차, 2026-12-16 확정 사양 반영): [docs/D06-4_drive_sensor_bom_plan.md](docs/D06-4_drive_sensor_bom_plan.md) · 한 장 요약 [docs/D06-4_summary.html](docs/D06-4_summary.html)
- 판정 시험: [tests/unit/test_judge.py](tests/unit/test_judge.py) (`uv run pytest -q`)
- 다음 단계(백로그): [D03 맨 아래](docs/D03_requirements.md#다음-단계백로그)

이번 범위는 첫 프로젝트 4주에 맞춘 MVP다. 줄이기 전 판은 태그 `full-scope-day3`, 브랜치 `day4-scene-full`에 있다.

## 폴더

<table>
<tr><th width="160" align="left">폴더</th><th width="720" align="left">들어갈 것</th></tr>
<tr><td><code>docs/</code></td><td>산출물 문서 D번호_이름.md(D01_problem.md, D02_charter.md …), 그림 <code>img/</code>, 데모 영상 <code>media/</code></td></tr>
<tr><td><code>scenes/</code></td><td>MuJoCo 장면 XML (4일차 장면 v0)</td></tr>
<tr><td><code>models/</code></td><td>모니터암 모델. <b>현행 저장소 시뮬레이션 모델은 이전 외형 4차 <code>monitor_arm_v4.xml</code></b>(스텝모터·균형 스프링·27인치 기준; 2026-12-16 확정 C 1단·E110·일체형 24인치 미반영), 대조용 외형 전용 모델 <code>monitor_arm_exterior_v4.xml</code>·<code>torque_exterior_v4.xml</code>, 자세·경유·후퇴 <code>exterior_v4/overrides.json</code>. v1·v2·v3은 4차 이전 이력</td></tr>
<tr><td><code>scripts/</code></td><td>확인 코드: check_scene.py(장면), check_reach.py(닿는지), check_basecam.py(받침 카메라 시야·ToF), check_torque.py(구동 토크·70% 규칙, 다섯 자세), check_torque_paths.py(전환 경로 전체 토크·정지 시간), check_gas_spring.py(J2·J3 가스 스프링 2개안의 이상화 계산, 2026-12-14), check_clamp.py(클램프 당김력·넘어짐 여유, 이 저장소 질량 기준), check_paths.py(전환 간격·일찍 감지), recline_leave.py(기대기에서 떠나는 순서), make_keyframes.py(keyframe 생성), check_webcam.py(옛 웹캠 시야, 4차 장면에는 없음), plot_reach.py·render_scene.py(그림), demo_motion.py(데모), v2_candidates.py(v2 후보 비교)</td></tr>
<tr><td><code>src/</code></td><td>로봇 프로그램 (04 스테이지부터)</td></tr>
<tr><td><code>tests/</code></td><td>시험 (3일차 판정 시험부터, 7일차 test_torque.py·test_scene_sensors.py)</td></tr>
<tr><td><code>logs/</code></td><td>실행 기록, 구현 요청 기록</td></tr>
</table>

## 환경 맞추기

```bash
git clone https://github.com/0c9h1j5/eye-level-monitor-arm.git
cd eye-level-monitor-arm
uv sync
# 장면 열기 (맥은 python 대신 mjpython)
uv run mjpython -m mujoco.viewer --mjcf=scenes/desk.xml
```
