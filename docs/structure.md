# 구조 대응표 — 눈높이 자동 모니터암

04 Development · 근거 [D06 시스템 구조](D06_architecture.md)(블록도·인터페이스 표), [D06-6 소프트웨어 구조서](D06-6_software.md)(모듈 표), [D09](D09_development.md), [D06-3](D06-3_mechanism.md), [D08](D08_risk.md), [D04](D04_tests.md) · 이 표대로 폴더를 만든다.

## ① 블록 → 층 → 폴더

| 블록 (D06·D06-6) | 층 | 저장소 자리 |
|---|---|---|
| 센서·인식 `read_person` | 감지 | `src/eye_level_arm/perception/perception.py` |
| 사람 상태 해석 `PostureMonitor`·`LeanDetector` | 감지 | `src/eye_level_arm/perception/posture.py` |
| 상태 기계 `Fsm` | 판단 | `src/eye_level_arm/decision/fsm.py` |
| 목표 `screen_target` | 행동 | `src/eye_level_arm/control/target.py` |
| 역기구학 `solve` | 행동 | `src/eye_level_arm/control/ik.py` |
| 이동 `plan_move`·`time_profile`·`joint_command`·`alignment_error` | 행동 | `src/eye_level_arm/control/motion.py` |
| 설치·균형 `estimate_mass`·`monitor_state`·`install_limits`·`install_pinch`·`balance_advice`·`torque_within_limit`·`brake_holds` | 행동 | `src/eye_level_arm/control/install.py` |
| 안전 감시 `clearances`·`gap_violation`·`encoder_fault`·`link_alive`·`hold_command`·`brake_command`·`lock_state`·`LoopWatchdog` | 안전 | `src/eye_level_arm/safety/safety.py` |
| PC 알림·생존 신호 `show_popup`·`heartbeat` | 연결 | `src/eye_level_arm/io/notify.py` |
| 시뮬레이터 연결 (`mj_step`) | 연결 | `src/eye_level_arm/io/sim.py` (11일차 통합 때 채운다) |
| 기록 `log_event`·`write_result` | 기록 | `src/eye_level_arm/logging/logger.py` |
| 판정 `judge_episode` | 기록 | `src/eye_level_arm/logging/judge.py` |
| 주고받는 값 `PersonState` 등 | 패키지 루트 | `src/eye_level_arm/interfaces.py` |
| 상태 기계 시작점 | 패키지 루트 | `src/eye_level_arm/run.py` |
| 설정값 읽는 곳 | 패키지 루트 | `src/eye_level_arm/config.py` |

메모:

- `posture.py`는 사람 상태(PersonState)를 `PostureEvents`로 바꾸는 10 Hz 해석이라 감지 층에 둔다. 행동을 부르지 않고, 제안할지는 상태 기계(`fsm`)가 정한다(D06-6 흐름도에서 인식 → 자세 판단 → 상태 기계 순서이고, 실행 위치 표에서도 인식과 같은 PC에서 10 Hz로 돈다).
- `install.py`는 감지·판단·보호가 섞여 있지만, 이동 계획이 `torque_within_limit`를 쓰고 구동 상한이 여기서 나오므로 행동 층에 통째로 둔다. 파일 안에서 층을 가른 것은 11일차 이후 일이다.
- `interfaces.py`는 어느 층에도 넣지 않는다. 층 폴더에 넣으면 층끼리 import가 생기기 때문이다.
- 층 규칙: 감지는 행동을 부르지 않고 판단만 행동을 부른다. `mujoco`를 직접 쓰는 코드는 연결 층(`io/sim.py`)과 감지 층(`perception`)만 쓴다. 지금 코드에서 어긋난 곳은 [마지막 절](#층-규칙에서-어긋난-곳)에 적었다.

## ② 다른 설계 문서 → 저장소 자리

| 설계 문서의 것 | 저장소 자리 |
|---|---|
| 기구 모델 (D06-3·D06-4) | `models/monitor_arm_v4.xml` 등 기존 그대로 |
| 장면 (D07) | `scenes/desk.xml` 등 기존 그대로 |
| 숫자: 주기 2 ms·인식 50걸음마다·PC 신호 0.4 s (D06) | `config/arm.toml` |
| 숫자: 눈–화면 거리 sit 530·recline 580·stand 599 mm, J2 소프트 한계 1.0382 rad (D06-3) | `config/arm.toml` |
| 숫자: 사람 간격 50 mm·물건 간격 40 mm·정지 1 s 안·일찍 감지 0.60 s·감지 지연 상한 0.1 s (D08) | `config/arm.toml` |
| 모듈 표 한 줄 (D06-6·D09) | `docs/spec/<층>_<파일>.md`, 점검표는 `docs/spec/<층>_<파일>_check.md` |
| 상태 기계 시작점 | `src/eye_level_arm/run.py` |
| 시험 U·S·I·T (D04) | `tests/unit/`·`tests/fsm/`·`tests/integration/`·`tests/system/` |
| 그림·영상 | `docs/img/generated/<스크립트>/`, 손으로 만든 것은 `docs/img/manual/`, 영상은 `docs/media/generated/<스크립트>/` |
| 번호 없는 참고 설명 | `docs/reference/` |

`config/arm.toml`의 값은 설계 문서 기준의 사본이다. 이번 정리에서는 코드 안의 상수(Fsm의 `PROPOSE_S` 등)를 바꾸지 않았고, 코드가 설정값을 읽게 잇는 것은 11일차 통합 때 한다.

## 시험 파일 배정

기존 `tests/*.py`를 수준별 폴더로 옮겼다. 파일 안의 시험 값은 바꾸지 않았고, 옮긴 뒤의 경로와 import만 고쳤다.

| 수준 | 파일 | 근거 |
|---|---|---|
| 단위 `unit/` | test_judge.py | U-16 `judge_episode` |
| 단위 `unit/` | test_loop_watchdog.py | U-24 `LoopWatchdog` |
| 단위 `unit/` | test_j2_soft_limit.py | U-25 J2 소프트 한계 |
| 단위 `unit/` | test_fk_dh.py | D06-3 DH 정기구학 함수 |
| 단위 `unit/` | test_clamp.py | `check_clamp` 계산 함수 |
| 단위 `unit/` | test_gas_spring.py | `check_gas_spring` 계산 규칙 |
| 단위 `unit/` | test_power.py | 전원 계산 |
| 단위 `unit/` | test_torque.py | `check_torque` 계산 함수 |
| 단위 `unit/` | test_brake.py | `check_brake` 계산 함수 |
| 전이 `fsm/` | test_fsm_recline.py | S TR-51~58 기대기 출발 순서 |
| 전이 `fsm/` | test_lean_warning.py | S-21 숙이기 경고 (자세 감지기 단위 시험도 함께 들어 있다) |
| 전이 `fsm/` | test_mount_lock.py | S TR-61~63 잠금 전이 (U-23 `lock_state` 시험도 함께 들어 있다) |
| 통합 `integration/` | test_scene_sensors.py | 장면·모델·센서를 이은 회귀 시험 |
| 통합 `integration/` | test_exterior_v4.py | 모델과 확인 코드 값을 이은 회귀 시험 |
| 통합 `integration/` | test_torque_paths.py | 경로와 토크를 이은 회귀 시험 |
| 통합 `integration/` | test_hold.py | 전원 꺼짐·일찍 감지를 이은 회귀 시험 |
| 통합 `integration/` | test_install.py | 설치 자세 물리 회귀 시험 |
| 시스템 `system/` | (아직 없음) | D04의 T 시험(30회 평가)은 12일차에 넣는다 |

## 폴더 트리

```
eye-level-monitor-arm/
├─ README.md
├─ AGENTS.md
├─ pyproject.toml
├─ uv.lock
├─ config/
│  └─ arm.toml
├─ models/
│  ├─ monitor_arm_v4.xml
│  ├─ monitor_arm_exterior_v4.xml
│  ├─ torque_exterior_v4.xml
│  ├─ monitor_arm_v1.xml
│  ├─ monitor_arm_v2.xml
│  ├─ monitor_arm_v3.xml
│  ├─ monitor_v3.xml
│  └─ exterior_v4/
├─ scenes/
│  ├─ desk.xml
│  ├─ desk_exterior_v4.xml
│  ├─ monitor.xml
│  └─ arm/
├─ src/
│  └─ eye_level_arm/
│     ├─ __init__.py
│     ├─ interfaces.py
│     ├─ config.py
│     ├─ run.py
│     ├─ perception/
│     │  ├─ __init__.py
│     │  ├─ perception.py
│     │  └─ posture.py
│     ├─ decision/
│     │  ├─ __init__.py
│     │  └─ fsm.py
│     ├─ control/
│     │  ├─ __init__.py
│     │  ├─ target.py
│     │  ├─ ik.py
│     │  ├─ motion.py
│     │  └─ install.py
│     ├─ safety/
│     │  ├─ __init__.py
│     │  └─ safety.py
│     ├─ logging/
│     │  ├─ __init__.py
│     │  ├─ logger.py
│     │  └─ judge.py
│     └─ io/
│        ├─ __init__.py
│        ├─ notify.py
│        └─ sim.py
├─ tests/
│  ├─ unit/
│  ├─ fsm/
│  ├─ integration/
│  └─ system/
├─ docs/
│  ├─ README.md  structure.md  dev_log.md
│  ├─ D01~D09 문서와 D06-4_summary.html
│  ├─ spec/
│  ├─ reference/
│  ├─ img/
│  │  ├─ generated/
│  │  └─ manual/
│  └─ media/
│     └─ generated/
├─ scripts/
├─ blender/
├─ logs/
└─ results/
```

트리에서 자세한 파일 목록은 생략한 폴더가 있다(`models/exterior_v4/` 안의 메시·JSON, `scenes/arm/`, `scripts/`·`blender/`의 파일, `docs/`의 D 문서 파일들, `docs/img/generated/` 아래 스크립트별 폴더의 그림들, `tests/` 수준 폴더 안의 시험 파일들). 폴더와 위에서 이름 든 파일은 실제 자리와 같다.

## 층 규칙에서 어긋난 곳

이번 정리에서는 위치와 import만 고쳤고 아래는 고치지 않았다.

- `mujoco`를 `TYPE_CHECKING`으로만 가져오는 줄이 `perception`·`posture`·`target`·`ik`·`motion`·`install`·`safety`·`logger`·`notify` 9개 파일에 있다. 실행할 때는 쓰이지 않지만, 층 규칙(연결 층과 감지 층만 `mujoco`)과는 어긋난다.
- 여러 함수가 `(model, data)`를 인자로 받는다(`ik.solve`, `motion.plan_move`·`joint_command`·`alignment_error`, `install.estimate_mass`·`balance_advice`·`torque_within_limit`·`brake_holds`, `safety.clearances`·`path_clearances`·`hold_command`). 지금은 빈 틀이지만 구현하면 행동·안전 층이 `mujoco`를 쓰게 된다. 어느 층이 장면을 잴지는 구현 전에 정해야 한다.
- `fsm`이 브레이크 풀기 값(`RELEASE`, `Command.brake_release`)을 직접 정한다. 설계(D06-5·D06-6)에서는 브레이크 명령이 `safety.brake_command`의 일이다(아직 빈 틀).
- `posture.LeanDetector`가 쓰는 `PersonState`는 `TYPE_CHECKING` import에 없었다(주석으로만 쓰는 이름이라 실행은 된다).
- `PostureMonitor.set_reference`의 docstring이 근거를 TR-14라고 적었다. 기준 자세 교체는 TR-20(도착)이다(D06-5·D06-6).
