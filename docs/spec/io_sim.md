# 최소 장면과 정지 토크 명세

[io/sim.py](../../src/eye_level_arm/io/sim.py)는 실물 통신 없이 동작한다.

| 규칙 | 함수와 입출력 | 근거 | 시험 |
|---|---|---|---|
| 1 | `ArmSim.step(q_cmd)`에 6축 명령(rad)을 넣어 MuJoCo 한 걸음을 진행한다. 이후 각도(rad)와 각속도(rad/s)를 읽는다. | [D06-6](../D06-6_software.md) · [T-33](../D04_tests.md) | test_run.py 간접 |
| 2 | `StopTorqueModel.ratio(q, v)`가 각도(rad)와 속도(rad/s)로 정지 감속을 가정해 J2·3·4의 절대 토크(N·m)에 계수를 곱하고 한도로 나눈 비율을 반환한다. | D06-6 · T-32 | test_path_stop.py |

[점검표](io_sim_check.md)
