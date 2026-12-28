# 최종 외형 모델

| 파일 | 내용 |
|---|---|
| [monitor_arm.step](monitor_arm.step) | 최종 외형 모델의 영점 자세 STEP(J2 축 239 mm, 받침 책상 위 117.5 mm, 전체 높이 815 mm). 외형·회전 부품, 걸쇠·볼트·조임 손잡이, 쉬는 자세 받침 패드, J2 끝 멈춤 핀·슬롯, 접촉 스위치 자리, 받침 앞 렌즈 창·스피커 점 띠, 모니터 뒷면 통풍 구멍, 아랫면 거리 센서 창 2개. 내부 구동 부품 없음 |
| [monitor_arm_params.md](monitor_arm_params.md) | 높이·받침, 걸쇠·볼트·손잡이와 급정지 계산, 통풍 구멍, 거리 센서 창, 받침 앞면, 받침 안 배치, 겉모양 색, 확인 결과 |
| [monitor_arm_joints.txt](monitor_arm_joints.txt) | 관절 축·원점·범위, 받침 렌즈·거리 센서·스피커·받침 패드 좌표, 쉬는 자세 |
| [inertia_exterior.json](inertia_exterior.json) | 최종 외형 링크별 질량·관성(받침, J1~J6 뒤 링크, 화면 2.5 kg 포함). 토크·정지 감속 계산([check_stop_decel.py](../../scripts/check_stop_decel.py))에 쓴다. 실측 전 |
| [monitor_arm.xml](monitor_arm.xml), `meshes/`, [mass_estimate.json](mass_estimate.json) | MuJoCo MJCF와 링크별 메시 29개, 질량 근사(약 11.07 kg). 최종 높이(J2 축 239 mm) STEP에서 만들었다. 질량은 이전 높이 값 그대로이고 관성만 새 메시로 다시 냈다. 받침 앞 카메라와 거리 센서 2개가 들어 있다. 쉬는 자세 키프레임은 (0, 20, 56.6, 0, 0, 0)이다. 장면 [scenes/desk_final.xml](../../scenes/desk_final.xml)이 include로 불러온다(메시 경로는 `scenes/` 기준). 이전 높이 확인 결과는 [docs/reference/final/mujoco.md](../../docs/reference/final/mujoco.md), 재현 스크립트는 [scripts/final/](../../scripts/final/) |

관절 범위와 쉬는 자세의 기준값은 [최종 사양 기준표](../../docs/final_spec.md#4-관절-범위와-쉬는-자세)에 있다. 이전 형상 STEP·MJCF와 전체 매개변수표는 [models/history/](../history/README.md)와 [docs/reference/final/v14_params.md](../../docs/reference/final/v14_params.md)에 기록으로 둔다. Fusion 원본(.f3d)은 작성 컴퓨터의 로컬 경로가 파일 안에 남아 있어 넣지 않았다.
