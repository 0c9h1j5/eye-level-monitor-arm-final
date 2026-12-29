# 사람 모의 입력 명세와 점검

[read_person(model, data, inputs)](../../src/eye_level_arm/perception/perception.py)는 장면 인자를 쓰지 않는다. 대본의 시각(s), 눈 위치(m), 시선 단위벡터와 선택 입력인 어깨(y, z, m)·손바닥·확인을 받아 `PersonState`를 돌려준다. 어깨 입력을 생략하면 눈보다 0.2 m 아래, 좌우 ±0.2 m로 둔다. 손바닥과 확인의 기본값은 거짓이다.

[U-01](../D04_tests.md)은 [통합 시험](../../tests/system/test_run.py)에서 간접 확인했다. 독립 단위 시험은 없다. 실행기는 손바닥·정지를 별도로 넣는다. 새 주먹은 [전이 시험](../../tests/fsm/test_fist.py)에서 직접 넣으며 영상 인식은 구현하지 않았다.
