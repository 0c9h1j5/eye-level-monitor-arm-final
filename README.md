# 눈높이 자동 모니터암

앉기·기대기·서기로 자세를 바꾸면 사용자 PC가 맞춤을 제안하고, 손바닥으로 승인하면 화면을 눈높이로 옮기는 6축 모니터암이다. 대표 이동은 5초 안에 끝나고 승인부터 6초 안에 눈–화면 거리 0.50~0.70 m, 기준선 오차 ±30 mm에 들어오는 것이 목표다. 숙이면 화면을 그대로 두고 알린다.

![최종 외형 모델 v14](docs/img/final/final_a_front34.png)

화면은 2.5 kg 이하의 얇은 일체형이다. 중력 보상 스프링과 J2·J3 유지 브레이크 없이 하모닉 감속기와 모터로 자세를 유지하고, 정전 때는 보조전원으로 쉬는 자세까지 10°/s로 천천히 내려와 받침에 앉은 뒤 단락 제동으로 멈추도록 설계했다. 모든 성능·안전 수치는 계산 모델 결과이며 실측 전이다. 시험 통과는 판단·안전 논리의 회귀 시험이며 제품 검증이 아니다. 조건부 도달 추정에서 서기 눈높이는 닿지 않고 앉기는 설치 조건에 달려 있다. [위험 평가와 실측 통과 조건](docs/D08_risk.md)을 확인한다.

[1~8일차 문서 안내](docs/days.md) · [최종 사양 기준표](docs/final_spec.md) · [외형 기준](docs/D01-1_look_reference.md) · [CMF 제안](docs/cmf.md) · [부품표](docs/D06-4_drive_sensor_bom_plan.md) · [문서 지도](docs/README.md) · [개발 기록](docs/dev_log.md)

## 실행

```sh
uv sync
uv run pytest -q
uv run python scripts/check_links.py
```

[실행 환경](docs/D02-2_env.md) · [구조 대응표](docs/structure.md) · [시험 목록](docs/D04_tests.md)

현재 MuJoCo 장면의 팔은 이전 외형의 회귀 모델이다. 판단·안전 논리 확인에 쓰며, 최종 외형의 도달·간격 판정은 [남은 작업](docs/D07_scene.md)이다.
