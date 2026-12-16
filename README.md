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
- D06-3 기구 설계서(6일차, 2026-12-14 외형 4차로 정렬): [docs/D06-3_mechanism.md](docs/D06-3_mechanism.md)
- [외형 4차 DH 표와 정기구학](docs/D06-3_mechanism.md#dh-파라미터와-정기구학) 확인: `uv run --frozen python scripts/check_fk_dh.py`
- 외형 4차 값 대조표(옛 v3 → 4차, 계산 결과·미검증): [docs/exterior_v4_alignment.md](docs/exterior_v4_alignment.md)
- 설치·초기 세팅 9단계(2026-12-14 승인 A안, D01 To-Be·D06-5): 배송·개봉 → 책상 고정·외장 어댑터 전원 연결(빈 팔이 장착 위치로 천천히 이동 뒤 브레이크 고정) → 모니터 원터치 체결(2중 잠금) → 센서·PC 연결(VESA 판 단자 → 짧은 USB-C → 암 → USB 하나) → 초기 세팅(부하 읽기·가스 스프링 장력 나사) → 자리에 앉기 → 기본 자세 등록 → 손바닥 신호 연습 → 첫 맞춤·평소 사용. 이전 순서(전원 → 모니터 달기 → 나사 균형)는 대체했다. 잠금 감지 접점은 R-20으로 요구했으나 센서·잠금 강도는 미검증, 무게 읽기 정확도는 미충족. 안전 대책(2026-12-15): 잠금 미확인 이동 금지·이동 중 정지(R-20), 제어 루프 watchdog 논리(R-21, 하드웨어 차단은 미검증), J2 소프트 한계 검토(`scripts/check_j2_soft_limit.py`, 숙이기가 닿지 않아 미적용).
- 설계 전제(2026-12-14 결정, 2026-12-15 승인): 뒷벽이 없는 책상이 전제이고 벽 설치 옵션·R-09는 삭제했다(번호 유지). 설치 주의: 책상 뒤 가장자리 뒤로 팔이 최대 252 mm 나오므로 그만큼 비워 둔다(R-16). J2 토크(2026-12-16): 외형은 4차(v10) 그대로 두고 J2 보상 기구는 실물 제작 단계의 과제로 남긴다. 가스 스프링 2개안의 J2 67%는 이상화 값(실부품 113%)이고, 계산상 통과한 혼합안(J2 71%)은 4차 외형에 들어가지 않는다(D06-3, 계산 모델 기준·실물 검증 안 함). 모니터는 일체형(24인치 경량급, 아래에 물건 감지 센서)으로 확정했다. 위의 설치 순서 중 부하 읽기·장력 나사는 가스 2개안 전제라 다시 정해야 한다.
- D06-4 구동·센서·BOM 설계서(7일차, 확정): [docs/D06-4_drive_sensor_bom_plan.md](docs/D06-4_drive_sensor_bom_plan.md) · 한 장 요약 [docs/D06-4_summary.html](docs/D06-4_summary.html)
- 판정 시험: [tests/test_judge.py](tests/test_judge.py) (`uv run pytest -q`)
- 다음 단계(백로그): [D03 맨 아래](docs/D03_requirements.md#다음-단계백로그)

이번 범위는 첫 프로젝트 4주에 맞춘 MVP다. 줄이기 전 판은 태그 `full-scope-day3`, 브랜치 `day4-scene-full`에 있다.

## 폴더

<table>
<tr><th width="160" align="left">폴더</th><th width="720" align="left">들어갈 것</th></tr>
<tr><td><code>docs/</code></td><td>산출물 문서 D번호_이름.md(D01_problem.md, D02_charter.md …), 그림 <code>img/</code>, 데모 영상 <code>media/</code></td></tr>
<tr><td><code>scenes/</code></td><td>MuJoCo 장면 XML (4일차 장면 v0)</td></tr>
<tr><td><code>models/</code></td><td>모니터암 모델. <b>기준은 외형 4차 <code>monitor_arm_v4.xml</code></b>(구동·균형 스프링·센서 포함), 대조용 외형 전용 모델 <code>monitor_arm_exterior_v4.xml</code>·<code>torque_exterior_v4.xml</code>, 확정 자세·경유·후퇴 <code>exterior_v4/overrides.json</code>. v1·v2·v3은 4차 이전 이력</td></tr>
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
