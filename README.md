# 눈높이 자동 모니터암

앉거나 기대거나 일어서면 사용자 PC에서 맞춤을 제안합니다. 손바닥으로 승인하면 4초 안에 눈–화면 거리 0.50~0.70 m와 기준선 오차 ±30 mm를 맞추는 것이 목표입니다. 숙이면 화면을 그대로 두고 경고합니다.

![모니터암 r7](docs/img/manual/r7/diag.png)

[그림 출처와 자세별 모습](docs/D01-1_look_reference.md) · [문서 지도](docs/README.md) · [부품표](docs/D06-4_drive_sensor_bom_plan.md) · [개발 기록](docs/dev_log.md)

PC 연결이 끊기면 보드가 외장 전원으로 안전모드에 들어갑니다. 정전 때는 예비 전원으로 8초 동안 휴식 자세로 내려갑니다. [위험 평가와 미검증 항목](docs/D08_risk.md)을 확인하세요.

## 실행

```sh
uv sync
uv run pytest -q
uv run python scripts/check_links.py
```

[실행 환경](docs/D02-2_env.md) · [구조 대응표](docs/structure.md) · [시험 목록](docs/D04_tests.md)

현재 MuJoCo 장면은 회귀 시험용입니다. E110과 C 1단 형상, 거리 센서 시야와 실제 정지 시간은 [남은 검증](docs/D07_scene.md)에 포함됩니다.
