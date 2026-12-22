# 최종 외형 모델

| 파일 | 내용 |
|---|---|
| [monitor_arm.step](monitor_arm.step) | 최종 외형 모델의 영점 자세 STEP(외형·회전 부품, 걸쇠, 쉬는 자세 받침 패드, J2 끝 멈춤 핀·슬롯, 접촉 스위치 자리. 내부 구동 부품 없음) |
| [monitor_arm_params.md](monitor_arm_params.md) | 걸쇠·받침 패드·J2 끝 멈춤·스위치 자리 매개변수와 Fusion 교차 체적 검사 |
| [monitor_arm_joints.txt](monitor_arm_joints.txt) | 관절 축·원점·범위·쉬는 자세 |
| `monitor_arm_v14.xml`, `meshes_v14/`, `mass_estimate_v14.json` | MuJoCo MJCF와 링크별 메시 19개, 질량 근사. **이전 형상(쉬는 자세 J4 −43°, 패드·끝 멈춤 없음)에서 만든 것**이며 최종 형상으로 다시 만드는 중이다. 장면은 [scenes/desk_v14.xml](../../scenes/desk_v14.xml)(메시 경로는 `scenes/` 기준) |

관절 범위와 쉬는 자세의 기준값은 [최종 사양 기준표](../../docs/final_spec.md#4-관절-범위와-쉬는-자세)에 있다. 이전 형상 STEP과 전체 매개변수표는 [models/history/](../history/)와 [docs/reference/final/v14_params.md](../../docs/reference/final/v14_params.md)에 기록으로 둔다. Fusion 원본(.f3d)은 작성 컴퓨터의 로컬 경로가 파일 안에 남아 있어 넣지 않았다.
