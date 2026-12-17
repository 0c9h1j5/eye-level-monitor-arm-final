# 코드 명세 — control/install.py

> 작성 최현준 · 검토 최현준
> 상태 초안 · 근거 D06-5 설치 순서, D06-6 모듈 표, D04 U-09·U-20~U-22, R-15·R-16

전부 아직 빈 틀이다(`NotImplementedError`). 이 명세에서 자세히 보는 것은 `balance_advice`(D09 모듈 표)다.

## 함수

| 함수 | 입력 | 출력 | 근거 |
|---|---|---|---|
| `estimate_mass(model, data, torque_estimate)` | 토크 추정 6개(N·m), 지금 자세 | 모니터 무게 추정(kg, J4·J5) | D06-5 S0, R-15·R-16 |
| `monitor_state(mass_kg, stable_s, threshold_kg, min_s)` | 추정 무게(kg), 이어진 시간(s), 달림 기준 | `none`·`reading`·`attached` | D06-5 TR-48·49, D08 H-19 |
| `install_limits(mass_kg, phase)` | 추정 무게(kg), 설치 단계 | 관절 6개 구동 상한(N·m) | D06-5 설치 순서, D08 H-18 |
| `install_pinch(limit_nm, torque_estimate, q_command, q_encoder, limit_rad)` | 설치 상한·토크 추정(N·m), 명령·엔코더(rad), 임계(rad) | 상한에 붙은 채 밀린 관절 번호 | D06-5 TR-50, D08 H-18 |
| `balance_advice(model, data, torque_estimate, mass_kg, tolerance)` | 토크 추정(N·m), 추정 무게(kg), 허용차(N·m) | J2·J3별 `ok`·`tighten`·`loosen`, 범위 밖이면 `out_of_range` | D06-5 TR-01~04, R-16 |
| `torque_within_limit(model, data, q, mass_kg)` | 관절각(rad), 추정 무게(kg) | 정적 토크가 6축 모두 한도 안인가 | D08 H-01 |
| `brake_holds(model, data, q_encoder_before, q_encoder_after, limit_rad)` | 전류를 줄이기 전후 엔코더(rad), 상한(rad) | J2·J3 브레이크가 버티는가 | R-19, D08 H-16 |

## 규칙

| 번호 | 코드가 지킬 것 | 테스트 |
|---|---|---|
| R1 | `balance_advice`: 탐침에서 아래로 처지는 쪽은 `tighten`(TR-02), 위로 뜨는 쪽은 `loosen`(TR-03), 균형이면 `ok`다 | 없음 (D04 U-09 계획만 있음. `tests/integration/test_install.py`는 `scripts/check_install.py`의 물리 회귀이고 이 함수를 부르지 않는다) |
| R2 | `balance_advice`: 추정 무게가 2~7 kg(R-15) 밖이면 `out_of_range`다 | 없음 (D04 U-09) |
| R3 | `balance_advice`의 허용차 `tolerance`는 인자다. 값은 확인 필요이며, D09의 제안은 추정 오차 ±15%를 적용해 구한다는 것이다 | 없음 |
| R4 | `estimate_mass`: J4·J5 토크로 무게를 추정한다 (2·4.5·7 kg 시험안) | 없음 (D04 U-09) |
| R5 | `monitor_state`: 추정 무게 1.0 kg 이상이 0.02 s 이어지면 `attached` (임계·시간은 제안, 확인 필요) | 없음 (D04 U-21) |
| R6 | `install_limits`: 모니터 없음이면 J1·J6 정격의 20%·J4·J5 1.0 N·m, 달린 뒤에는 정적 토크 × 1.35까지만 올리고 설계 토크를 넘지 않는다 | 없음 (D04 U-22) |
| R7 | `install_pinch`: 상한에 붙은 채 오차가 임계를 넘는 관절을 돌려준다. 무게로 설명되는 밀림은 빼고 본다 (TR-50) | 없음 (D04 U-22) |
| R8 | `torque_within_limit`: 5자세 정적 토크가 6축 모두 한도 안인지 본다 (TR-01 조건) | 없음 (D04 U-09) |
| R9 | `brake_holds`: 브레이크를 건 채 0.5 s 동안 움직임이 상한(후보 0.05°, 확인 필요) 안이면 버틴 것이다 | 없음 (D04 U-20) |

문서 틈: `balance_advice`는 J2·J3별 `dict`를 돌려주는데 `Observation.balance`는 문자열 하나다. 두 값을 합치는 규칙은 정해지지 않았다.

## 설정값

- 무게 범위 2~7 kg(R-15), 달림 기준 1.0 kg·0.02 s, 설치 상한 값들은 설계 문서 기준이며 `config/arm.toml`에는 아직 없다.
- 허용차와 임계값은 인자로 받는다. 확정 전까지는 제안값임을 코드에 적는다(D06-6 규칙).

## 하지 않는 것

- 나사를 직접 돌리지 않는다. 방향만 알려준다.
- 팝업을 띄우지 않는다(`io/notify.py`).
- 모니터가 달렸는지는 `monitor_state`가 본다. `balance_advice`는 달린 뒤 균형 방향만 본다.
