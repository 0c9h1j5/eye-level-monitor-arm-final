# 사람 모의 입력 명세

[read_person(model, data, inputs)](../../src/eye_level_arm/perception/perception.py)는 장면 인자를 쓰지 않는다. 대본의 시각(s), 눈 위치(m), 시선 단위벡터와 선택 입력인 어깨(y, z, m)·손바닥·확인을 받아 `PersonState`를 돌려준다. 어깨 입력을 생략하면 눈보다 0.2 m 아래, 좌우 ±0.2 m로 둔다. 손바닥과 확인의 기본값은 거짓이다.

| 규칙 | 입력과 출력 | 근거 | 시험 |
|---|---|---|---|
| 1 | 시각(s), 눈·어깨(m), 시선 단위벡터 → 사람 상태 | [D06-6](../D06-6_software.md) · [U-01](../D04_tests.md) | test_run.py 간접 |
| 2 | 손바닥·확인(bool) → 사람 상태의 두 신호. 새 주먹 기본값은 거짓 | D06-6 · U-01 | 선택 입력 직접 시험 없음 |

[점검표](perception_perception_check.md)
