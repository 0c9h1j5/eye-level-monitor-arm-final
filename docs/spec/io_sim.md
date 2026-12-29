# 최소 장면과 정지 토크 명세 및 점검

[io/sim.py](../../src/eye_level_arm/io/sim.py)는 실물 통신 없이 동작한다.

| 시험 | 함수와 입출력 | 점검 범위 |
|---|---|---|
| T-33 | `ArmSim.step(q_cmd)`가 6축 명령(rad)을 넣고 MuJoCo를 한 걸음 진행한다. 이후 각도(rad)와 각속도(rad/s)를 읽는다. | [통합 대본](../../tests/system/test_run.py)에서 추적값으로 간접 확인했다. 사람 몸과 물건 메시가 없는 최소 장면이다. |
| T-32 | `StopTorqueModel.ratio(q, v)`가 각도(rad)와 속도(rad/s)에서 정지 감속을 가정하고 J2·3·4의 절대 토크에 계수를 곱해 한도로 나눈다. | [경로 시험](../../tests/integration/test_path_stop.py)에서 정지 비율 초과 시 연장·거부를 확인했다. 실제 전류와 제동 파형은 측정하지 않았다. |
