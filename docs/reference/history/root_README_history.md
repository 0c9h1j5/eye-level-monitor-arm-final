# 저장소 입구(README) 이전 판 기록

## 2026-12-22 문서 정리 전 본문

````markdown
# 눈높이 자동 모니터암

앉기·기대기·서기로 자세를 바꾸면 사용자 PC가 맞춤을 제안하고, 손바닥으로 승인하면 화면을 눈높이로 옮기는 6축 모니터암이다. 대표 이동(J1~J6 이동량 90·55·80·40·90·90°)을 5초 안에 끝내고 승인부터 6초 안에 눈–화면 거리 0.50~0.70 m, 기준선 오차 ±30 mm에 들어오는 것이 목표다. 다만 관절 속도 한도 때문에 앉기 → 기대기(최소 7.31 s)·앉기 → 서기(8.81 s) 전환은 5초 안에 끝나지 않는다([자세 전환 시간] (docs/D07_scene.md#자세-전환-시간)). 숙이면 화면을 그대로 두고 알린다.

![최종 외형 모델 v14 렌더, CMF 안 A] (docs/img/final_v14/renders/v14_A_front34_4x3.png)

화면은 2.5 kg 이하의 얇은 일체형이다. 중력 보상 스프링과 J2·J3 유지 브레이크 없이 하모닉 감속기와 모터로 자세를 유지하고, 정전 때는 보조전원으로 쉬는 자세까지 10°/s로 천천히 내려와 화면 아랫면을 기둥의 기울인 받침 패드에 얹고(패드 접촉 스위치로 확인) 단락 제동으로 멈추도록 설계했다. 모든 성능·안전 수치는 계산 모델 결과이며 실측 전이다. 시험 통과는 판단·안전 논리의 회귀 시험이며 제품 검증이 아니다. 조건부 도달 추정에서 서기 눈높이는 닿지 않는다(걸쇠 안쪽면을 책상 끝에 붙이는 설치 기준, 앉기·기대기 합격). [위험 평가와 실측 통과 조건] (docs/D08_risk.md)을 확인한다.

[1~8일차 문서 안내] (docs/days.md) · [최종 사양 기준표] (docs/final_spec.md) · [외형 기준] (docs/D01-1_look_reference.md) · [CMF 제안] (docs/cmf.md) · [부품표] (docs/D06-4_drive_sensor_bom_plan.md) · [문서 지도] (docs/README.md) · [개발 기록] (docs/dev_log.md)

## 실행

```sh
uv sync
uv run pytest -q
uv run python scripts/check_links.py
```

[실행 환경] (docs/D02-2_env.md) · [구조 대응표] (docs/D10_structure.md) · [시험 목록] (docs/D04_tests.md)

시험이 쓰는 MuJoCo 장면(`scenes/desk.xml`)의 팔은 이전 외형의 회귀 모델이며 판단·안전 논리 확인에 쓴다. 최종 외형 v14는 별도 MJCF·장면(`scenes/desk_v14.xml`)으로 자세·충돌·정전 복귀 경로를 확인했다([v14 MuJoCo 확인] (docs/D07_scene.md#최종-외형-v14-mujoco-확인)). 이 장면을 시험에 연결하는 일은 남아 있다.

| 대표 자세 (MuJoCo, 쉬는 자세는 이전 v14) | 정전 복귀 경로 재생 (이전 시간 배분, 재시간화 최장 27.83 s) |
|---|---|
| ![대표 자세] (docs/img/final_v14/mujoco/a_pose_sheet.png) | ![정전 복귀] (docs/img/final_v14/mujoco/c_power_loss_return.png) |

````
