# 이전 외형 모델 기록

| 파일 | 내용 |
|---|---|
| monitor_arm_v14.step | 최종 모델 직전 판의 STEP. 쉬는 자세 J4 −43°에서 받침에 닿지 않고, 걸쇠 아래 패드가 상판과 4 mm 겹치며, J2 끝 멈춤과 스위치 자리가 없다. 이전 MuJoCo 확인 자료([docs/reference/history/final_v14/v14_mujoco.md](../../docs/reference/history/final_v14/v14_mujoco.md))와 렌더가 이 형상에서 만들어졌다 |
| [v14_mjcf/](v14_mjcf/monitor_arm_v14.xml) | 위 STEP에서 만든 MJCF(`monitor_arm_v14.xml`)와 메시 19개, 질량 근사(쉬는 자세 키프레임 J4 −43°). 장면은 `scenes/history/desk_v14.xml`, 재현 스크립트는 `scripts/history/final_v14/` |

최종 모델은 [models/final/monitor_arm.step](../final/monitor_arm.step)과 [models/final/monitor_arm.xml](../final/monitor_arm.xml)이다.
