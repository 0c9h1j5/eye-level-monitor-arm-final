# 코드 명세 — perception/posture.py

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D03 ②③, D06-6 모듈 표, D06-5 전이표, D04 U-02·U-03

`PostureMonitor`는 아직 빈 틀이다(전부 `NotImplementedError`). `LeanDetector`는 구현돼 있다.

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| `PostureMonitor.__init__(reference)` | 기준 자세의 사람 상태(m) | 객체 | D03 ②③ |
| `PostureMonitor.update(person, t)` | 사람 상태(m), 시각(s) | `PostureEvents`(자세 변화·고개 내밂·자리 비움·숙이기) | R-04, R-06, D06-5 |
| `PostureMonitor.set_reference(person)` | 도착한 때의 사람 상태(m) | 기준 자세 교체, 억제 해제 | D06-5 TR-20 |
| `PostureMonitor.suppress(person)` | 무응답·시간 초과 때의 어깨(m) | 30 mm 안에서는 다시 묻지 않음 | D06-5(같은 자세) |
| `LeanDetector.__init__(seated)` | 등록한 앉기 사람 상태(m) | 객체 (기준은 바꾸지 않는다) | R-13 |
| `LeanDetector.update(person, t)` | 사람 상태(m), 시각(s) | 숙이기이면 True | R-13, D06-6 |

## 규칙

| 번호 | 코드가 지킬 것 | 테스트 |
|---|---|---|
| R1 | 어깨가 앞뒤 80 mm·위아래 100 mm를 넘게 변한 상태가 3 s 이어지면 `posture_changed` (숙이기는 제외) | 없음 (D04 U-02 계획만 있음) |
| R2 | 어깨는 그대로인데 눈만 앞으로 50 mm 넘게 나온 상태가 10 s 이어지면 `head_forward` | 없음 (D04 U-02) |
| R3 | 얼굴이 1 s 넘게 안 보이면 `absent` | 없음 (D04 U-02) |
| R4 | `suppress` 뒤에는 그 어깨에서 30 mm 안이면 다시 묻지 않고, 벗어나거나 `set_reference`를 하면 해제한다 | 없음 (D04 U-03) |
| R5 | `set_reference`는 도착(TR-20) 때 기준 자세를 지금 자세로 바꾼다 | 없음 |
| R6 | `LeanDetector`: 앞으로 80 mm 초과가 3.0 s 이어지는 동안만 True. 중간에 끊기면 시간을 다시 센다 | `tests/fsm/test_lean_warning.py::test_threshold_and_interrupted_lean` |
| R7 | 어깨 높이가 등록한 앉은 높이보다 150 mm 넘게 높으면 서 있는 것으로 보고 경고하지 않고 시간도 다시 센다 | `test_standing_forward_80mm_for_3s_gives_no_warning`, `test_standing_plus_360mm_forward_100mm_3s_gives_no_warning`, `test_upper_limit_boundary_and_standing_up_midway_resets_timer` |
| R8 | 아래쪽 높이 제한은 없다 (앉은 높이 -150 mm, -0.50 m 아래에서도 경고한다) | `test_seated_minus_150mm_forward_100mm_3s_warns`, `test_no_lower_height_limit` |
| R9 | 기대기 자세에서는 경고하지 않는다 | `test_recline_gives_no_warning` |
| R10 | 실제 장면 keyframe에서는 lean만 True이고 recline·stand·head_forward는 False다 | `test_mujoco_lean_warning` |
| R11 | 얼굴이 안 보이면 숙이기 시간을 초기화한다 | 없음 |

## 설정값

- `PostureMonitor` 쪽 숫자(80 mm·100 mm·3 s, 눈 50 mm·10 s, 얼굴 1 s, 억제 30 mm)는 설계 문서 기준이다. `config/arm.toml`에는 아직 없다.
- `LeanDetector`의 값은 코드에 있다: `FORWARD_M` 0.080 m, `HOLD_S` 3.0 s, `SEATED_Z_ABOVE` 0.150 m. 마지막 값은 제안값(실측 전, D03 R-13 비고)이다.

## 하지 않는 것

- 이동·제안·팝업을 하지 않는다. 제안할지는 상태 기계(`decision/fsm.py`)가 정한다.
- 화면 목표를 계산하지 않는다(`control/target.py`).
- 문서 틈: `PostureMonitor.update`의 인자에 `LeanDetector`의 결과가 없다. 숙이기를 `posture_changed`에서 빼고 `shoulder_forward`를 누가 채우는지는 정해지지 않았다.
