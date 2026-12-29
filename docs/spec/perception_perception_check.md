# 사람 모의 입력 점검표

[명세](perception_perception.md)

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | read_person | [test_run.py](../../tests/system/test_run.py) | 대본의 눈과 어깨 전달을 간접 확인했다. 독립 U-01 시험은 없다. |
| 2 | read_person과 실행기 | [test_fist.py](../../tests/fsm/test_fist.py)는 전이만 확인 | 실행기는 손바닥과 정지를 따로 넣고, 전이 시험은 주먹을 직접 넣는다. 카메라 인식은 미구현이다. |
