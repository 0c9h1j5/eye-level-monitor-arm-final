# 이전 외형 모델 기록

| 파일 | 내용 |
|---|---|
| monitor_arm_v14.step | 최종 모델 직전 판의 STEP. 쉬는 자세 J4 −43°에서 받침에 닿지 않고, 걸쇠 아래 패드가 상판과 4 mm 겹치며, J2 끝 멈춤과 스위치 자리가 없다. 이전 MuJoCo 확인 자료([docs/reference/history/final_v14/v14_mujoco.md](../../docs/reference/history/final_v14/v14_mujoco.md))와 렌더가 이 형상에서 만들어졌다 |
| [monitor_arm_low_base.step](monitor_arm_low_base.step) · [매개변수](monitor_arm_low_base_params.md) · [관절 표](monitor_arm_low_base_joints.txt) | 받침을 높이기 전 최종 외형(J2 축 174 mm, 받침 책상 위 82.5 mm, 전체 높이 750 mm, 쉬는 자세 화면–책상 95.1 mm). 서기 도달이 약 83 mm 모자라 받침 +35 mm·기둥 +30 mm로 바꿨다. 이 높이의 MJCF는 아래 `low_base_mjcf/`에 있고, MuJoCo 확인 자료(`docs/reference/final/`)는 이 높이에서 만든 것이다 |
| [low_base_mjcf/](low_base_mjcf/monitor_arm_low_base.xml) | 위 STEP에서 만든 MJCF(`monitor_arm_low_base.xml`)와 메시 19개, 질량 근사. 장면은 `scenes/history/desk_low_base.xml` |
| [v14_mjcf/](v14_mjcf/monitor_arm_v14.xml) | `monitor_arm_v14.step`에서 만든 MJCF(`monitor_arm_v14.xml`)와 메시 19개, 질량 근사(쉬는 자세 키프레임 J4 −43°). 장면은 `scenes/history/desk_v14.xml`, 재현 스크립트는 `scripts/history/final_v14/` |

최종 모델은 [models/final/monitor_arm.step](../final/monitor_arm.step)과 [models/final/monitor_arm.xml](../final/monitor_arm.xml)이다.
