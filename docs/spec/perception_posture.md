# 코드 명세 — perception/posture.py

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D03 ② R-04·06·13, D06-6 모듈 표, D06-5 전이표, D04 U-02·U-03

`PostureMonitor`가 최초 등록 기준의 `LeanDetector`를 소유한다. [U-02 시험](../../tests/unit/test_posture_monitor.py)으로 경계를 확인한다.

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| `PostureMonitor.__init__(reference)` | 기준 자세의 사람 상태(m) | 객체 | D03 ② R-04·06·13 |
| `PostureMonitor.update(person, t)` | 사람 상태(m), 시각(s) | `PostureEvents`(자세 변화·고개 내밂·자리 비움·숙이기) | R-04, R-06, D06-5 |
| `PostureMonitor.set_reference(person)` | 도착한 때의 사람 상태(m) | 기준 자세 교체, 억제 해제 | D06-5 S-19 |
| `PostureMonitor.suppress(person)` | 무응답·시간 초과 때의 어깨(m) | 30 mm 안에서는 다시 묻지 않음 | D06-5(같은 자세) |
| `LeanDetector.__init__(seated)` | 등록한 앉기 사람 상태(m) | 객체 (기준은 바꾸지 않는다) | R-13 |
| `LeanDetector.update(person, t)` | 사람 상태(m), 시각(s) | 숙이기이면 True | R-13, D06-6 |

## 규칙

| 번호 | 코드가 지킬 것 | 근거 | 테스트 |
|---|---|---|---|
| R1 | 어깨가 앞뒤 80 mm 또는 위아래 100 mm를 넘게 변한 상태가 3 s 이어지면 `posture_changed` (숙이기는 제외) | D03 R-04 | test_change |
| R2 | 어깨가 기준에서 30 mm 안인데 눈만 앞으로 50 mm 넘게 나온 상태가 10 s 이어지면 `head_forward` | D03 R-06 | test_head_and_absence |
| R3 | 얼굴이 1 s 넘게 안 보이면 `absent` | D03 판정 기준 | test_head_and_absence |
| R4 | `suppress` 뒤에는 그 어깨에서 30 mm 안이면 다시 묻지 않고, 벗어나거나 `set_reference`를 하면 해제한다 | D06-5 이전 판의 같은 자세 억제 | test_suppress_and_arrival |
| R5 | `set_reference`는 도착(S-19) 때 기준 자세를 지금 자세로 바꾼다 | D06-5 S-19 | test_suppress_and_arrival |
| R6 | `LeanDetector`는 앞으로 80 mm 초과가 3.0 s 이어지는 동안만 True를 반환한다. 중간에 끊기면 시간을 다시 센다. | D03 R-13 | `test_threshold_and_interrupted_lean` |
| R7 | 어깨 높이가 등록한 앉은 높이보다 150 mm 넘게 높으면 서 있는 것으로 보고 경고하지 않고 시간도 다시 센다 | D03 R-13 제안 | `test_standing_forward_80mm_for_3s_gives_no_warning`, `test_standing_plus_360mm_forward_100mm_3s_gives_no_warning`, `test_upper_limit_boundary_and_standing_up_midway_resets_timer` |
| R8 | 아래쪽 높이 제한을 두지 않는다 (앉은 높이 -150 mm, -0.50 m 아래에서도 경고한다) | D03 R-13 | `test_seated_minus_150mm_forward_100mm_3s_warns`, `test_no_lower_height_limit` |
| R9 | 장면의 기대기 자세는 앞으로 나온 조건을 충족하지 않는다 | D03 R-13·D07 회귀 장면 | `test_recline_gives_no_warning` |
| R10 | 회귀 장면 keyframe에서는 lean만 True이고 recline·stand·head_forward는 False다 | D03 R-13·D07 회귀 장면 | `test_mujoco_lean_warning` |
| R11 | 얼굴이 한 표본이라도 안 보이면 자세 변화·고개 내밂·숙이기의 유지 시간을 모두 초기화한다. 부재 판정은 1 s 초과다 | D03 R-04·06·13과 얼굴 부재 판정 | test_single_missing_frame_restarts_timer |
| R12 | 숙임 거리, 유지 시간, 앉은 높이 상한은 `[posture]`에서 읽는다. | D03 R-13·D09 | `test_lean_limits_follow_config` |

**한계** 10 Hz에서 얼굴이 한 프레임만 가려져도 자세 변화·숙임은 다시 3 s, 고개 내밂은 다시 10 s가 필요하다. 짧은 유실이 반복되면 실제 자세가 이어져도 제안이나 경고가 계속 억제될 수 있다.

## 설정값

- `PostureMonitor` 쪽 숫자(80 mm·100 mm·3 s, 눈 50 mm·10 s, 얼굴 1 s, 억제 30 mm)는 설계 문서 기준이다. `config/arm.toml`의 [posture]에서 읽는다.
- `LeanDetector`는 [arm.toml](../../config/arm.toml)의 `[posture]`를 읽는다. `lean_forward_m`은 0.080 m, `lean_hold_s`는 3.0 s, `seated_z_above_m`은 0.150 m다. 마지막 값은 실측 전 제안이다(D03 R-13).

## 하지 않는 것

- 이동·제안·팝업을 하지 않는다. 제안할지는 상태 기계(`decision/fsm.py`)가 정한다.
- 화면 목표를 계산하지 않는다(`control/target.py`).
- 숙임 후보는 즉시 자세 변화에서 제외하고 3 s 뒤 `shoulder_forward`를 채운다.
