# 명세 점검 — safety/scene_gap

[명세](safety_scene_gap.md) · [전체 재시험](../D13_checks.md)

| 확인 대상 | 시험·근거 | 확인 범위 |
|---|---|---|
| scene, align_legs | [다리 연결 시험](../../tests/integration/test_leg_anchor.py) | 150·185 cm 앉기·기대기·전환·서기의 골반 기준과 무릎 연결을 확인했다. 시드 229의 35초에 골반과 넓적다리 기준 높이가 모두 0.97681 m였다. |
| nearest | [실행 기록](../../logs/day13/final/episodes/results.csv) | 60판의 각 1,201표본에서 사람과 고정 물건까지의 거리를 따로 측정했다. |
| yaw_path_clear | [하강 계획](../../src/eye_level_arm/control/motion.py) | 표 밖 J1 회전과 손목 0°인 경로에서 고정 세 자세로 검사한다. 실시간 충돌·사람 간격은 미판정이다. |
