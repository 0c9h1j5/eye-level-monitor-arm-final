# 최종 외형 모델 v14

`monitor_arm_v14.step`은 Fusion 매개변수 모델 v14의 영점 자세 STEP이다(외형·회전 부품만, 내부 구동 부품 없음). 관절 범위와 쉬는 자세는 [최종 사양 기준표](../../docs/final_spec.md#4-관절-범위와-쉬는-자세), 매개변수는 [v14 매개변수](../../docs/reference/final/v14_params.md)에 있다. MuJoCo용 MJCF는 `monitor_arm_v14.xml`(STEP을 형상 변경 없이 메시로 바꾼 `meshes_v14/` 19개, 질량 근사 `mass_estimate_v14.json`)이고, 장면은 [scenes/desk_v14.xml](../../scenes/desk_v14.xml)이다. 메시 경로는 `scenes/` 기준이라 장면 파일로 연다. 확인 결과는 [D07](../../docs/D07_scene.md#최종-외형-v14-mujoco-확인), 재현은 [v14 MuJoCo 자료](../../docs/reference/final/v14_mujoco.md)에 있다.
