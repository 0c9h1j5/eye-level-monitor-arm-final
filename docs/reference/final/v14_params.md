# 최종 외형 모델 v14 사용자 매개변수

Fusion 매개변수 모델 v14의 사용자 매개변수 이름과 식이다(길이 mm, 각도 deg). v13c 대비 `Arm1_L`, `Wall_Min`, `Run_Gap`, `Bearing_Run_Gap`, `Link2_Tip_Chamfer`(C2.5), `Wrist_Ear_X`(귀 외면 ±32.2), `Wrist_Bot_Dz`, `Edge_C`(모서리 C0.6), `Pad_R`(패드 R2), 천공 부채꼴 간격이 추가·변경됐다. [최종 사양](../../final_spec.md) · [v13c 매개변수표](v13c_params.md) · [STEP](../../../models/final/monitor_arm_v14.step)

| 이름 | 값 또는 식 |
|---|---|
| J2_z | 174 mm |
| J3_z | J2_z + Arm1_L |
| J4_y | -235 mm |
| J5_y | -281 mm |
| J6_z | 553 mm |
| Barrel_R | 41 mm |
| Barrel_W | 54 mm |
| Ear_R | Barrel_R |
| Ear_T | 15 mm |
| Ear_Gap | 1 mm |
| Cap_R | 38.5 mm |
| Cap_D | 1.5 mm |
| Link1_Bar_W | 50 mm |
| Link2_Tongue_W | 34 mm |
| Tongue_R | 31 mm |
| Wrist_Ear_R | 32 mm |
| Wrist_Ear_T | 12 mm |
| Wrist_Cap_R | 29 mm |
| Wrist_Block_W | 60 mm |
| Gimbal_Cap_R | 24 mm |
| Gimbal_T | 11.5 mm |
| Rotor_R | 41 mm |
| Rotor_T | 8 mm |
| Hub_R | 53 mm |
| Hub_Bore_R | 42 mm |
| Mon_W | 612 mm |
| Mon_H | 364 mm |
| Mon_T | 19 mm |
| Plinth_H | 13.5 mm |
| Wedge_Top_Z | 88 mm |
| J1_Col_R | 44 mm |
| Link1_Ear_X | Barrel_W / 2 + Ear_Gap + Ear_T |
| Link2_Neck_Y1 | 78 mm |
| Link2_Ear_X | Barrel_W / 2 + Ear_Gap + Ear_T |
| pocket_gap | Run_Gap |
| Wrist_Slot_R | Tongue_R + Run_Gap |
| J1_z | 89 mm |
| J5_z | 572 mm |
| J6_y | -333 mm |
| Wrist_Side_W | 70 mm |
| Link1_Shoulder_Z | 182 mm |
| Link1_Bar_Z0 | 268 mm |
| Link1_Back_Y | 32 mm |
| Link1_Ear_R | 42 mm |
| Link2_Ear_R | 42 mm |
| Link2_Neck_X1 | 23 mm |
| Link2_Neck_Y2 | 10 mm |
| Link2_Tip_Y | -J4_y - Link2_Tip_Clear_R |
| Link2_TipTop_Y | 212.8 mm |
| Link2_TipBot_Y | 210.3 mm |
| Link2_Neck_X2 | 42.4 mm |
| Link2_Tip_X | Link2_Tongue_W / 2 |
| Link2_Top0 | 21.6 mm |
| Link2_Bot0 | -11.9 mm |
| Link2_Top1 | 36.5 mm |
| Link2_Bot1 | -5 mm |
| Link_Cap_D | 2 mm |
| Link2_Chamfer | 4.5 mm |
| Link2_Tip_Clear_R | 33 mm |
| Link2_Plan_H | 60 mm |
| Link1_Thickness | 40 mm |
| Link1_Sh_dY | 3 mm |
| Link1_Flare_Dz0 | 44 mm |
| Link1_Flare_Dz1 | 19 mm |
| Link1_Flare_HW | 26.56 mm |
| Link1_Flare_dY | 3.1 mm |
| Link1_Chamfer | 6 mm |
| Link1_Plan_H | 60 mm |
| Plate_T | 8 mm |
| Desk_Z | Plinth_H - Plate_T |
| Clamp_W | 80 mm |
| Plinth_Top_HW | 75.5 mm |
| Plinth_Top_Y0 | -78.5 mm |
| Plinth_Top_Y1 | 146.5 mm |
| Plinth_Taper | 10.5 deg |
| Base_End_Y | Plinth_Top_Y1 - Plate_T * tan(Plinth_Taper) |
| Clamp_Depth | 49.5 mm |
| Clamp_Back_T | 11 mm |
| Clamp_Jaw_T | 10 mm |
| Clamp_Back_H | 69.5 mm |
| Clamp_Screw_Y | Base_End_Y - 33.5 mm |
| Clamp_Screw_R | 9 mm |
| Clamp_Pad_R | 16 mm |
| Clamp_Screw_L | 28 mm |
| Clamp_Pad_T | 6 mm |
| Deck_Slope | 34.91 deg |
| Deck_C | Wedge_Top_Z * cos(Deck_Slope) + 52 mm * sin(Deck_Slope) |
| Deck_T | 1.2 mm |
| Deck_V0 | 0.85 mm |
| Deck_Len | 103.3 mm |
| Deck_HW0 | 58.6 mm |
| Deck_HW1 | 69.46 mm |
| Deck_Hole_D | 2.5 mm |
| Deck_Hole_V0 | 7.5 mm |
| Deck_Pitch_V | 6.662 mm |
| Deck_Cols | 11 |
| Deck_Rows | 14 |
| Wrist_Bot_Dz | 36.15 mm |
| Wrist_Flat_Y | 263 mm |
| Wall_Min | 2 mm |
| Run_Gap | 2 mm |
| Bearing_Run_Gap | 1 mm |
| Arm1_L | 365 mm |
| Link2_Tip_Chamfer | 2.5 mm |
| Wrist_Ear_X | 32.2 mm |
| Edge_C | 0.6 mm |
| Pad_R | 2 mm |
| Deck_Pitch_Top | 9.816 mm |
| Deck_Pitch_Bot | 11.65 mm |

## 조인트 표

```text
조인트 표 v14 (축 / 범위 / 쉬는 자세)
J1 Z (0,0,89)      -170 ~ +170   쉼 0
J2 X (0,0,174)     -35 ~ +20     쉼 +20
J3 X (0,0,539)     -164.2 ~ +58.5 쉼 +56.6
J4 X (0,-235,539)  -43 ~ +48     쉼 -43
J5 Z (0,-281,572)  -93 ~ +93     쉼 0
J6 Y (0,-333,553)  -92 ~ +92     쉼 0
화면 수직 조건: J2+J3+J4 = 0

남은 충돌 6건 (72조합 중)
J3=58.5, J4=+48, J5=0, J6 = -92/0/+92, J2 = -35 또는 +20 -> Link1 대 모니터(패널·쉘)
제어 조건: J3가 큰 구간에서는 J4를 먼저 내릴 것. J2=+20이면 J4<=-4, J2=-35이면 J4<=+4. J4 +48은 J5를 0이 아니게 돌린 뒤에만 허용. 하강 순서: J4 음수 -> J5·J6 0 복귀 -> 하강.
```
