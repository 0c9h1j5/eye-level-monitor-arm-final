# 최종 외형 모델

| 파일 | 내용 |
|---|---|
| [monitor_arm.step](monitor_arm.step) | 최종 외형 모델의 영점 자세 STEP(외형·회전 부품, 걸쇠, 쉬는 자세 받침 패드, J2 끝 멈춤 핀·슬롯, 접촉 스위치 자리. 내부 구동 부품 없음) |
| [monitor_arm_params.md](monitor_arm_params.md) | 걸쇠·받침 패드·J2 끝 멈춤·스위치 자리 매개변수와 Fusion 교차 체적 검사 |
| [monitor_arm_joints.txt](monitor_arm_joints.txt) | 관절 축·원점·범위·쉬는 자세 |
| [monitor_arm.xml](monitor_arm.xml), `meshes/`, [mass_estimate.json](mass_estimate.json) | MuJoCo MJCF와 링크별 메시 19개, 질량 근사(약 11.07 kg). 최종 STEP을 형상 변경 없이 메시로 바꿨고 쉬는 자세 키프레임은 (0, 20, 56.6, 0, 0, 0)이다. 장면 [scenes/desk_final.xml](../../scenes/desk_final.xml)이 include로 불러온다(메시 경로는 `scenes/` 기준). 확인 결과는 [docs/reference/final/mujoco.md](../../docs/reference/final/mujoco.md), 재현 스크립트는 [scripts/final/](../../scripts/final/) |

관절 범위와 쉬는 자세의 기준값은 [최종 사양 기준표](../../docs/final_spec.md#4-관절-범위와-쉬는-자세)에 있다. 이전 형상 STEP·MJCF와 전체 매개변수표는 [models/history/](../history/README.md)와 [docs/reference/final/v14_params.md](../../docs/reference/final/v14_params.md)에 기록으로 둔다. Fusion 원본(.f3d)은 작성 컴퓨터의 로컬 경로가 파일 안에 남아 있어 넣지 않았다.
