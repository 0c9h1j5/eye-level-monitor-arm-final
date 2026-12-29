# 최소 장면과 정지 토크 점검표

[명세](io_sim.md)

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 1 | ArmSim.step | [T-33](../../tests/system/test_run.py) | 최소 장면의 관절 추적값을 통합 실행에서 간접 확인했다. 사람 몸과 물건 메시는 없다. |
| 2 | StopTorqueModel.ratio | [T-32](../../tests/integration/test_path_stop.py) | 계획 경로에서 정지 비율 초과 시 연장·거부를 확인했다. 실제 전류와 제동 파형은 측정하지 않았다. |
