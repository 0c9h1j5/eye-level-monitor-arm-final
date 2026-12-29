# 최종 외형 모델 매개변수

문서 v1.1 · 2026-12-29

[monitor_arm.step](monitor_arm.step)의 Fusion 매개변수 모델 값이다. 받침을 35 mm, 기둥을 30 mm 높여 J2 축이 239 mm가 된 최종 치수다(높이를 정한 과정은 [D06-3](../../docs/D06-3_mechanism.md#받침-높이를-정한-과정)). 이 문서는 지금 모델의 값만 적고, 이전 높이(J2 174 mm)의 매개변수는 [기록](../history/monitor_arm_low_base_params.md)에 있다. 좌표는 모델 좌표(mm)이고 +Z가 위, 사용자는 −Y 쪽, J1 축은 X = Y = 0이며 책상 윗면은 Z 5.5다. 관절·렌즈·센서·스피커·받침 패드 좌표는 [monitor_arm_joints.txt](monitor_arm_joints.txt)에 있다.

## 1. 높이와 받침

| 항목 | 값 | 매개변수 |
|---|---:|---|
| 받침 윗면 | Z 123 (책상 위 117.5) | Wedge_Top_Z |
| 기둥 | J1_z 124 → J2 239, 길이 115 | J1_z = Wedge_Top_Z + 1, J2_z |
| J3 / J4 / J5 / J6 | Z 604 / (−235, 604) / (−281, 637) / (−333, 618) | J2_z + Arm1_L 등 |
| 전체 높이 (직립, 책상 위) | 815 | — |
| 받침 폭 (아래 / 윗면) | 154 / 118.7 | Base_Bot_HW, Base_Side_Ang (옆 기울기 9.15°) |
| 받침 길이 (앞끝 → 뒤끝) | 238.0 (앞끝 Y −90.0, 뒤끝 Y 148) | Base_Front_Top_Y −59, Base_Front_Ang 15.81°, Base_Back_Y |
| 앞 경사면 | 길이 113.8, 위로 15.81° | Base_Front_Ang |
| 윗면 뒤 모서리 / 뒤 경사 | Y 52 / 46.7° (뒤 경사 아래 모서리 Y 148, Z 21) | Base_Top_Back_Y, Base_Back_Z, Deck_Slope (식) |
| 받침판·고무 앞끝 | Y −88.4 | Plinth_Top_Y0 (앞 경사 아래 모서리를 따라감) |

- 받침 쐐기의 옆·앞 스케치는 위 매개변수로 완전 구속되어 있다.
- 뒤 경사 위 천공 데크(구멍 154개)는 뒤 경사 아래 모서리에서 잰다(Deck_Bot_M, Deck_Hole_B0). 높이를 바꿔도 경사면 아래쪽에 붙어 따라간다.

## 2. 죔쇠와 볼트

**구조**
- 받침판은 금속 판 6 mm와 바닥 고무 2 mm(`Base_Rubber`)로 되어 있다. 고무는 죔쇠 자리에 없다.
- 죔쇠 세로판 윗끝은 금속 판 아랫면에 바로 닿는다.
- 접시머리 M6 × 16 볼트 3개가 폭 80 mm 안에 간격 26.7 mm로 있다. 머리는 판 윗면보다 0.2 mm 아래다.
- 매개변수: Rubber_T, Bolt_D, Bolt_Head_D, Bolt_L, Bolt_Sink, Bolt_Clear_D, Bolt_Hole_Extra, Bolt_Y, Bolt_Pitch, Bolt_N
- 책상 두께는 26~53 mm(Desk_T)를 지원한다. 패드는 늘 상판 아랫면에 닿는다.

**조임 손잡이**
- 지름 34, 높이 12, 손가락 홈 8개다.
- 밑면 가운데에 육각 렌치 홈(맞변 8, 깊이 6, `Knob_Hex_AF`, `Knob_Hex_Depth`)이 있다.
- 홈 바닥에서 나사 끝까지 6 mm, 옆벽은 최소 9.4 mm다.

**패드**
- 나사 끝에서 따로 도는 회전 패드다(겉모습은 모델 그대로).

**정지 하중** (정지 감속 150 ms 사양. 최종 외형 질량, 독립 검수 방식, [check_stop_decel.py](../../scripts/check_stop_decel.py))

| 경우 | 넘어짐 모멘트 | 패드 힘 | 조임 상당 0.2·F·d |
|---|---:|---:|---:|
| 책상 뒤로 뻗음 (J2 −35, J3 −145, J4 7), 정적 | 12.33 N·m | 548 N | 2.0 N·m |
| 모든 도달 상태의 가장 나쁜 감속 순간, 150 ms | 17.79 N·m | 791 N | **2.85 N·m** |
| 검수 반례(5 s 이동 가운데), 150 ms | 10.33 N·m | 459 N | 1.65 N·m |
| 참고: 같은 탐색, 50 ms(이전 가정, 모터로 낼 수 없음) | 35.97 N·m | 1,599 N | 5.75 N·m |
| J1 ±90° 옆으로 뻗음, 150 ms 가장 나쁜 순간(옆 들림, 고무 옆 끝 X ±73.4 mm 축, 지레 73.4 mm). 볼트군 비틀림 최대 수직축 7.03 N·m, 볼트 하나 전단 136 N(항복 대비 54.7배, 수평력을 모두 볼트가 받는다고 둔 상한) | 23.83 N·m | 325 N | 1.17 N·m |

150 ms 정지 때 가장 낮은 안전율(Al 6061-T6): 받침판 6 mm 7.45, 볼트 M6 8.8 8.01. 세로판·턱·나사 빠짐은 50 ms 값(9.67·10.6·9.53)보다 크다.

손잡이는 렌치로 5.55 N·m까지 조인다. 같은 5.55 N·m도 마찰에 따라 축력이 1,233 N(K 0.25)~3,030 N(나사산 마찰 0.15만)으로 달라지므로 상판별 축력 시험이 필요하다. 원목 상판은 시험 전 대상 밖이다.
- 렌치 홈(Al 손잡이): 평균 면압 84 MPa, 국부 최대 168 MPa, 항복 대비 3.28 / 1.64
- 손잡이–나사 맞물림은 형상 모델에 없다. 제작 도면에서 추가한다(안: 나사 끝 맞변 10 × 4 육각 돌기를 손잡이 윗면 육각 자리에 끼우고 고정제로 빠짐 방지, 평균 74 MPa)
- 상판 면압은 3,030 N이면 3,030 N ÷ 804 mm² ≈ 3.77 MPa까지 갈 수 있다(침엽수 원목 C24 직각 압축 2.5 MPa를 넘을 수 있음).

## 3. 모니터 뒷면 통풍 구멍 (J6_Monitor)

- 268개를 막힌 구멍(깊이 Vent_Depth 2)으로 냈다. 띠 2개가 v ±137(Vent_Band_V)에 있고 줄은 3개씩이다.
- 줄 간격은 Vent_Row_Pitch 7.8, 가로 간격은 Vent_Col_Pitch 9다. 가운데 줄은 반 칸 어긋난다.
- 지름은 Vent_D1\~D8(1.2\~4.0)이다.
- 1/4 스케치 1개를 절삭한 뒤 좌우·위아래로 대칭 복사했다(`Vent_*`).

## 4. 모니터 아랫면 거리 센서 창 2개 (`Monitor_ToF_*`)

- ST VL53L7CX 기준이다(측정 시야 60° × 60°, 시제품 보드 Pololu 3418).
- 창 위치는 u ±153이다(ToF_N 2, ToF_Pitch 306, 첫 창 −(ToF_N − 1)/2 · ToF_Pitch).
- 창 크기는 10 × 5.5(ToF_W, ToF_H)이고, 0.3 mm 들어가 있으며(ToF_Recess), 유리는 1 mm(ToF_Window_T)다.
- 폭 5.5는 ST AN5962 공식(제외 영역 74° + 공차 2°, 에어갭 0.4 mm 이하)에서 나온 값이다. 투광 각 73.8°도 가리지 않는다.
- 조립 조건:
  - 에어갭 0.4 mm 이하, 송·수광 사이 차광재
  - 940 nm 투과율 87 퍼센트 이상인 IR 투과 유리
  - 빛샘을 줄이려면 0.5 mm 유리가 더 낫다.
- Pololu 3418(13 × 18 × 3)은 화면 아래 높이(가정 3.5 mm)에 보드째 들어가지 않는다. 제품은 얇은 전용 기판을 쓴다.

## 5. 받침 앞면: 렌즈 창과 스피커 점 띠

**렌즈 창** (`Base_Cam_*`)
- 경사면 아래 모서리에서 면을 따라 Base_Cam_S 58 위, 가로 가운데다. 렌즈 중심은 (0, −74.2, 69.3)이고 책상 위 63.8이다.
- 짙은 유리 지름 19(Base_Cam_D)가 0.3 들어가 있다(Base_Cam_Recess, 유리 Base_Cam_Glass_T 1).
- 안에 렌즈 원 7(Base_Cam_Lens_D)과 흰 상태등 1.2(Base_Cam_LED_D, 렌즈 오른쪽 Base_Cam_LED_Off 6.5)가 있다.
- 시야 110° × 78° 기준으로 창 테두리 여유는 3.05 mm다. 렌즈 앞면이 면에서 3.66 mm보다 얕으면 가려지지 않는다.

**스피커 점 띠** (`Base_Spk_*`)
- 구멍 80개로, 렌즈 중심 기준이다(위치표와 위치·지름이 같음).
- 가로·세로 간격은 5.6(Base_Spk_Col_Pitch, Base_Spk_Row_Pitch)이고 홀수 줄은 반 칸 어긋난다.
- 지름은 Vent_D1\~D7(1.2\~3.6), 깊이는 Base_Spk_Depth 2다(받침 벽 2 mm 가정 → 실물에서는 관통).
- 1/4 스케치 1개를 절삭한 뒤 좌우(YZ)·위아래(렌즈 중심을 지나 면에 수직인 Base_Spk_Mirror_Plane)로 대칭 복사했다.
- 모든 구멍이 앞면 안에 있다. 가장자리까지는 옆 11.3, 아래 45.0, 위 42.8이고 렌즈 창까지는 3.78이다.

**스피커** (CE28N-4, 모델에 없음)
- 중심은 점 띠 가운데 u ±33.6이다. 받침 안에 둘 수 있는 중심 범위는 |u| 31.3~53이다.

## 6. 받침 안 배치 (측정만, 모델에 없음)

- 안쪽 부피는 약 2,520 cm³다(벽 2 mm 가정).
- 배치:
  - 24 V 전원 90 × 60 × 30: J1 모터 아래 바닥. 옆·위 틈 5 mm, 바닥 1 mm
  - 보조전원 24개: 뒤 바닥 2층
  - 보드 넷: 그 위
  - 10 × 10 mm 배선 길: 왼쪽 바닥에서 모터 옆까지. 바닥 구간과 세로 구간이 Z 24.5에서 4 × 10 mm로만 이어져 이음 구역 X −56\~−50, Y −15\~−5, Z 14.5\~24.5를 예약 구역에 더한다
- 부품 사이 가장 좁은 틈은 2.0 mm다(모듈 묶음 사이 1 mm).
- 12 W 발열이면 겉벽 약 +23 K, 안 공기 약 +46 K다(닫힌 상자 가정). 받침 통풍 구멍은 실제로 관통해야 하고 온도는 실측한다.
- 부품 크기 가운데 카메라 모듈·제어 보드·USB 허브·USB 오디오·5 V 변환기는 가정 크기다. 가정 크기와 좌표는 저장소 밖 작성 자료에 있다.

## 7. 겉모양

| 부위 | 겉모양 |
|---|---|
| 받침 쐐기(앞면 포함)·천공 데크·J1 기둥·긴 팔·짧은 팔·Monitor_Shell | 브러시드 그래파이트 (#6A6D71) |
| Cap_J2·Cap_J3·Cap_J4·손목 블록·J5 연결판 | 브러시드 실버 (#C4C7CA) |
| 쉬는 자세 받침 패드·받침 아래 띠·걸쇠·조임 손잡이 | CMF_Black_17181A_Matte (#17181A) |
| 바닥 고무·죔쇠 아래 패드 | 무광 검정 (#17181A) |
| 죔쇠 나사·볼트 | Steel - Satin |
| 화면 유리 | CMF_Screen_MatteBlack |
| 화면 카메라 창·거리 센서 창·받침 렌즈 창 유리 | CMF_SmokeGlass_1B1D1F |
| 받침 렌즈 원 / 상태등 | CMF_Screen_MatteBlack / CMF_White_Matte |

## 8. 확인

- 부품 간·책상 교차가 아홉 자세 모두 0이다.
  - 직립(0) / 쉬기(20, 56.6, 0) / 옛 키프레임 앉기(−35, 47.8, −22.5)·기대기(20, −31.7, 36) / 서기(−16, −41.7, 48)
  - 새 기준각(영상 자세표) 앉기(−35, 54, −22) / 기대기(20, −24.5, 36.5) / 후퇴(11.2, −11.7, 42.9) / 서기(−16, −41.7, 48)
- 쉬는 자세:
  - 화면 아랫면과 받침 패드 앞면이 0.1 mm 띄워 나란히 마주본다(패드 기울기 13.4°).
  - 화면–책상 160.1, 화면–받침 42.6이다.
- 받침 렌즈 시야([check_base_lens.py](../../scripts/check_base_lens.py), 렌즈와 J2 높이만 최종 값으로 바꾼 장면):
  - 앉은 사람의 가슴과 가슴 높이 손이 보인다.
  - 어깨 위 0.10 m 손은 쉬는 화면에 가린다.
- 매개변수 왕복 시험: Wedge_Top_Z, J2_z, Base_Cam_S, Desk_T, ToF_N, Knob_Hex_AF를 바꿨다 되돌렸다. 오류 0이고, 바디 29개·매개변수·타임라인이 그대로다.
- 내보낸 f3d를 다시 열어 확인했다:
  - 바디 29개, 스피커 구멍 80개, 통풍 구멍 268개, 센서 창 2개
  - 타임라인 193개, 오류 0
- Link2_Plan_Profile·Link2_Side_Profile 두 스케치는 완전 구속이 아니다(이번 판에서 바꾸지 않은 스케치).

## 부록: 사용자 매개변수 전체 (194개)

| 이름 | 식 | 값 | 단위 | 설명 |
|---|---|---:|---|---|
| J2_z | `239 mm` | 239.0 | mm |  |
| J3_z | `J2_z + Arm1_L` | 604.0 | mm |  |
| J4_y | `-Arm2_L` | -235.0 | mm |  |
| J5_y | `J4_y - 46 mm` | -281.0 | mm |  |
| J6_z | `J3_z + 14 mm` | 618.0 | mm |  |
| Barrel_R | `41 mm` | 41.0 | mm |  |
| Barrel_W | `54 mm` | 54.0 | mm |  |
| Ear_R | `Barrel_R` | 41.0 | mm |  |
| Ear_T | `15 mm` | 15.0 | mm |  |
| Ear_Gap | `1 mm` | 1.0 | mm |  |
| Cap_R | `38.5 mm` | 38.5 | mm |  |
| Cap_D | `1.5 mm` | 1.5 | mm |  |
| Link1_Bar_W | `50 mm` | 50.0 | mm |  |
| Link2_Tongue_W | `34 mm` | 34.0 | mm |  |
| Tongue_R | `31 mm` | 31.0 | mm |  |
| Wrist_Ear_R | `32 mm` | 32.0 | mm |  |
| Wrist_Ear_T | `12 mm` | 12.0 | mm |  |
| Wrist_Cap_R | `29 mm` | 29.0 | mm |  |
| Wrist_Block_W | `60 mm` | 60.0 | mm |  |
| Gimbal_Cap_R | `24 mm` | 24.0 | mm |  |
| Gimbal_T | `11.5 mm` | 11.5 | mm |  |
| Rotor_R | `41 mm` | 41.0 | mm |  |
| Rotor_T | `8 mm` | 8.0 | mm |  |
| Hub_R | `53 mm` | 53.0 | mm |  |
| Hub_Bore_R | `42 mm` | 42.0 | mm |  |
| Mon_W | `612 mm` | 612.0 | mm |  |
| Mon_H | `364 mm` | 364.0 | mm |  |
| Mon_T | `19 mm` | 19.0 | mm |  |
| Plinth_H | `13.5 mm` | 13.5 | mm |  |
| Wedge_Top_Z | `123 mm` | 123.0 | mm |  |
| J1_Col_R | `44 mm` | 44.0 | mm |  |
| Link1_Ear_X | `Barrel_W / 2 + Ear_Gap + Ear_T` | 43.0 | mm |  |
| Link2_Neck_Y1 | `78 mm` | 78.0 | mm |  |
| Link2_Ear_X | `Barrel_W / 2 + Ear_Gap + Ear_T` | 43.0 | mm |  |
| pocket_gap | `Run_Gap` | 2.0 | mm |  |
| Wrist_Slot_R | `Tongue_R + Run_Gap` | 33.0 | mm |  |
| J1_z | `Wedge_Top_Z + 1 mm` | 124.0 | mm |  |
| J5_z | `J3_z + 33 mm` | 637.0 | mm |  |
| J6_y | `J4_y - 98 mm` | -333.0 | mm |  |
| Wrist_Side_W | `70 mm` | 70.0 | mm |  |
| Link1_Shoulder_Z | `J2_z + 8 mm` | 247.0 | mm |  |
| Link1_Bar_Z0 | `J2_z + 94 mm` | 333.0 | mm |  |
| Link1_Back_Y | `32 mm` | 32.0 | mm |  |
| Link1_Ear_R | `42 mm` | 42.0 | mm |  |
| Link2_Ear_R | `42 mm` | 42.0 | mm |  |
| Link2_Neck_X1 | `23 mm` | 23.0 | mm |  |
| Link2_Neck_Y2 | `10 mm` | 10.0 | mm |  |
| Link2_Tip_Y | `-J4_y - Link2_Tip_Clear_R` | 202.0 | mm |  |
| Link2_TipTop_Y | `Arm2_L - 22.2 mm` | 212.8 | mm |  |
| Link2_TipBot_Y | `Arm2_L - 24.7 mm` | 210.3 | mm |  |
| Link2_Neck_X2 | `42.4 mm` | 42.4 | mm |  |
| Link2_Tip_X | `Link2_Tongue_W / 2` | 17.0 | mm |  |
| Link2_Top0 | `21.6 mm` | 21.6 | mm |  |
| Link2_Bot0 | `-11.9 mm` | -11.9 | mm |  |
| Link2_Top1 | `36.5 mm` | 36.5 | mm |  |
| Link2_Bot1 | `-5 mm` | -5.0 | mm |  |
| Link_Cap_D | `2 mm` | 2.0 | mm |  |
| Link2_Chamfer | `4.5 mm` | 4.5 | mm |  |
| Link2_Tip_Clear_R | `33 mm` | 33.0 | mm |  |
| Link2_Plan_H | `60 mm` | 60.0 | mm |  |
| Link1_Thickness | `40 mm` | 40.0 | mm |  |
| Link1_Sh_dY | `3 mm` | 3.0 | mm |  |
| Link1_Flare_Dz0 | `44 mm` | 44.0 | mm |  |
| Link1_Flare_Dz1 | `19 mm` | 19.0 | mm |  |
| Link1_Flare_HW | `26.56 mm` | 26.56 | mm |  |
| Link1_Flare_dY | `3.1 mm` | 3.1 | mm |  |
| Link1_Chamfer | `6 mm` | 6.0 | mm |  |
| Link1_Plan_H | `60 mm` | 60.0 | mm |  |
| Plate_T | `8 mm` | 8.0 | mm |  |
| Desk_Z | `Plinth_H - Plate_T` | 5.5 | mm |  |
| Clamp_W | `80 mm` | 80.0 | mm |  |
| Plinth_Top_HW | `75.5 mm` | 75.5 | mm |  |
| Plinth_Top_Y0 | `Base_Front_Top_Y - ( Wedge_Top_Z - Plinth_H ) * tan(Base_Front_Ang) + 1.6 mm` | -88.413 | mm |  |
| Plinth_Top_Y1 | `146.5 mm` | 146.5 | mm |  |
| Plinth_Taper | `10.5 deg` | 10.5 | deg |  |
| Base_End_Y | `Plinth_Top_Y1 - Plate_T * tan(Plinth_Taper)` | 145.017 | mm |  |
| Clamp_Depth | `49.5 mm` | 49.5 | mm |  |
| Clamp_Back_T | `11 mm` | 11.0 | mm |  |
| Clamp_Jaw_T | `10 mm` | 10.0 | mm |  |
| Clamp_Back_H | `69.5 mm` | 69.5 | mm |  |
| Clamp_Screw_Y | `Base_End_Y - 33.5 mm` | 111.517 | mm |  |
| Clamp_Screw_R | `9 mm` | 9.0 | mm |  |
| Clamp_Pad_R | `16 mm` | 16.0 | mm |  |
| Clamp_Screw_L | `28 mm` | 28.0 | mm |  |
| Clamp_Pad_T | `6 mm` | 6.0 | mm |  |
| Deck_Slope | `atan(( Wedge_Top_Z - Base_Back_Z ) / ( Base_Back_Y - Base_Top_Back_Y ))` | 46.736 | deg |  |
| Deck_C | `Wedge_Top_Z * cos(Deck_Slope) + Base_Top_Back_Y * sin(Deck_Slope)` | 122.166 | mm |  |
| Deck_T | `1.2 mm` | 1.2 | mm |  |
| Deck_Len | `103.3 mm` | 103.3 | mm |  |
| Deck_HW0 | `58.6 mm` | 58.6 | mm |  |
| Deck_HW1 | `69.46 mm` | 69.46 | mm |  |
| Deck_Hole_D | `2.5 mm` | 2.5 | mm |  |
| Deck_Pitch_V | `6.662 mm` | 6.662 | mm |  |
| Deck_Cols | `11` | 11.0 |  |  |
| Deck_Rows | `14` | 14.0 |  |  |
| Wrist_Bot_Dz | `36.15 mm` | 36.15 | mm |  |
| Wrist_Flat_Y | `Arm2_L + 28 mm` | 263.0 | mm |  |
| Wall_Min | `2 mm` | 2.0 | mm |  |
| Run_Gap | `2 mm` | 2.0 | mm |  |
| Bearing_Run_Gap | `1 mm` | 1.0 | mm |  |
| Arm1_L | `365 mm` | 365.0 | mm |  |
| Link2_Tip_Chamfer | `2.5 mm` | 2.5 | mm |  |
| Wrist_Ear_X | `32.2 mm` | 32.2 | mm |  |
| Edge_C | `0.6 mm` | 0.6 | mm |  |
| Pad_R | `2 mm` | 2.0 | mm |  |
| Deck_Pitch_Top | `9.816 mm` | 9.816 | mm |  |
| Deck_Pitch_Bot | `11.65 mm` | 11.65 | mm |  |
| J1_Col_Mid_dZ | `37 mm` | 37.0 | mm | column taper kink height above J1_z |
| J1_Col_R_Mid | `42 mm` | 42.0 | mm | column radius at taper kink |
| J1_Col_R_Top | `40.9 mm` | 40.9 | mm | column radius at top (inside J2 barrel) |
| J1_Col_Top_Gap | `3.2 mm` | 3.2 | mm | column top below J2 axis |
| Arm2_L | `235 mm` | 235.0 | mm | short arm J3-J4 length |
| Desk_T | `30 mm` | 30.0 | mm | desk top thickness (install: clamp back inner face on desk edge) |
| Clamp_Throat | `60 mm` | 60.0 | mm | desk top surface to jaw top |
| Desk_Edge_Y | `Base_End_Y - Clamp_Back_T` | 134.017 | mm | desk edge = clamp back inner face |
| Desk_T_Min | `Clamp_Throat - Clamp_Pad_T - Clamp_Screw_L` | 26.0 | mm | thinnest desk (screw fully out) |
| Desk_T_Max | `Clamp_Throat - Clamp_Pad_T` | 54.0 | mm | thickest desk (pad on jaw, screw in) |
| Rest_J2 | `20 deg` | 20.0 | deg | rest pose J2 (power-off seat) |
| Rest_J3 | `56.6 deg` | 56.6 | deg | rest pose J3 |
| Rest_J4 | `0 deg` | 0.0 | deg | rest pose J4: monitor bottom face seats on J1 rest pad |
| Pad_W | `40 mm` | 40.0 | mm | rest pad width (x) |
| Pad_H | `24 mm` | 24.0 | mm | rest pad height (z) |
| Pad_Top_dZ | `52 mm` | 52.0 | mm | rest pad top below J2 axis |
| Pad_Back_Y | `38 mm` | 38.0 | mm | rest pad back face (in column pocket), -y |
| Pad_Tilt | `90 deg - ( Rest_J2 + Rest_J3 + Rest_J4 )` | 13.4 | deg | pad face lean = monitor bottom face at rest |
| Pad_Front_Top | `46.132 mm` | 46.132 | mm | pad face at pad top, -y (0.1 mm short of monitor at rest) |
| J2_Min | `-35 deg` | -35.0 | deg | J2 lower limit (stop pin) |
| J2_Max | `20 deg` | 20.0 | deg | J2 upper limit (stop pin, rest seat) |
| Stop_R | `30 mm` | 30.0 | mm | J2 stop pin radius from J2 axis (straight below) |
| Stop_Pin_D | `6 mm` | 6.0 | mm | J2 stop pin diameter |
| Stop_Engage | `3 mm` | 3.0 | mm | pin depth into the ear slot |
| Stop_Clear | `0.25 mm` | 0.25 | mm | slot radial clearance each side |
| Stop_Delta | `asin(Stop_Pin_D / ( 2 * Stop_R ))` | 5.739 | deg | slot end offset so the pin flank touches at the limit |
| Switch_W | `12 mm` | 12.0 | mm | rest-contact switch seat width (x) |
| Switch_H | `12 mm` | 12.0 | mm | rest-contact switch seat height (z) |
| Switch_D | `6 mm` | 6.0 | mm | switch seat depth behind the pad pocket floor |
| Screw_Exposed | `Clamp_Throat - Desk_T - Clamp_Pad_T` | 24.0 | mm | screw length above the jaw (pad seated on the desk) |
| Knob_Gap | `1 mm` | 1.0 | mm | screw visible between jaw underside and knob even at the thinnest desk |
| Knob_Drop | `Clamp_Screw_L - Screw_Exposed + Knob_Gap` | 5.0 | mm | jaw underside to knob top |
| Knob_D | `34 mm` | 34.0 | mm | clamp knob diameter |
| Knob_H | `12 mm` | 12.0 | mm | clamp knob height |
| Knob_Groove_R | `4 mm` | 4.0 | mm | finger groove radius |
| Knob_Groove_Off | `1 mm` | 1.0 | mm | groove centre outside the knob rim (groove depth = R - Off) |
| Knob_Groove_N | `8` | 8.0 |  | finger grooves around the knob |
| Knob_Chamfer | `1 mm` | 1.0 | mm | knob edge chamfer |
| Rubber_T | `2 mm` | 2.0 | mm | base bottom rubber (desk contact only) |
| Bolt_D | `6 mm` | 6.0 | mm | M6 countersunk bolts plate -> clamp back |
| Bolt_Head_D | `12 mm` | 12.0 | mm | countersunk head diameter (ISO 10642 M6) |
| Bolt_L | `16 mm` | 16.0 | mm | bolt length incl. head |
| Bolt_Sink | `0.2 mm` | 0.2 | mm | head below the plate top |
| Bolt_Clear_D | `6.6 mm` | 6.6 | mm | clearance hole in the plate |
| Bolt_Hole_Extra | `2 mm` | 2.0 | mm | tapped hole deeper than the bolt tip |
| Bolt_Y | `Desk_Edge_Y + Clamp_Back_T / 2` | 139.517 | mm | bolt row on the clamp back centre line |
| Bolt_Pitch | `Clamp_W / 3` | 26.667 | mm | three bolts evenly in the clamp width |
| Bolt_N | `3` | 3.0 |  | bolts |
| Vent_Band_V | `137 mm` | 137.0 | mm | vent band centre above/below the back centre (J6_z) |
| Vent_Row_Pitch | `7.8 mm` | 7.8 | mm | vent row pitch (3 rows per band) |
| Vent_Col_Pitch | `9 mm` | 9.0 | mm | vent column pitch; middle row offset by half |
| Vent_Depth | `2 mm` | 2.0 | mm | blind vent depth into the back wall |
| Vent_D1 | `1.2 mm` | 1.2 | mm | vent diameter step 1 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D2 | `1.6 mm` | 1.6 | mm | vent diameter step 2 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D3 | `2 mm` | 2.0 | mm | vent diameter step 3 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D4 | `2.4 mm` | 2.4 | mm | vent diameter step 4 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D5 | `2.8 mm` | 2.8 | mm | vent diameter step 5 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D6 | `3.2 mm` | 3.2 | mm | vent diameter step 6 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D7 | `3.6 mm` | 3.6 | mm | vent diameter step 7 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| Vent_D8 | `4 mm` | 4.0 | mm | vent diameter step 8 (4.0 - 2.8*(/u//198)^1.25, 0.4 steps, min 1.2) |
| ToF_N | `2` | 2.0 |  | distance sensors under the screen (VL53L7CX), centred: first at -(ToF_N - 1)/2 * ToF_Pitch |
| ToF_Pitch | `306 mm` | 306.0 | mm | sensor window pitch (N 2: u = +-153, 1/4 and 3/4 of the 612 width) |
| ToF_W | `10 mm` | 10.0 | mm | window length along the screen width (Tx-Rx axis; 9.45 needed) |
| ToF_H | `5.5 mm` | 5.5 | mm | window width across the 19 mm bottom band, ends fully rounded (VL53L7CX exclusion cone, AN5962, air gap <= 0.4) |
| ToF_Recess | `0.3 mm` | 0.3 | mm | window face recessed above the monitor bottom face |
| ToF_Window_T | `1 mm` | 1.0 | mm | window thickness |
| Knob_Hex_AF | `8 mm` | 8.0 | mm | hex key socket in the knob underside, across flats (8 mm key) |
| Knob_Hex_Depth | `6 mm` | 6.0 | mm | hex socket depth from the knob underside |
| Base_Cam_S | `58 mm` | 58.0 | mm | base camera window centre, along the front slope from its bottom edge (slope 77.4 long) |
| Base_Cam_D | `19 mm` | 19.0 | mm | base camera window (dark glass) diameter |
| Base_Cam_Recess | `0.3 mm` | 0.3 | mm | glass face recessed below the front slope |
| Base_Cam_Glass_T | `1 mm` | 1.0 | mm | window glass thickness (pocket depth = recess + glass) |
| Base_Cam_Lens_D | `7 mm` | 7.0 | mm | lens circle seen in the window (concentric) |
| Base_Cam_LED_D | `1.2 mm` | 1.2 | mm | white status LED seen in the window |
| Base_Cam_LED_Off | `6.5 mm` | 6.5 | mm | status LED centre, to the right of the lens centre |
| Base_Spk_Col_Pitch | `5.6 mm` | 5.6 | mm | speaker dot band column pitch (odd rows offset by half) |
| Base_Spk_Row_Pitch | `5.6 mm` | 5.6 | mm | speaker dot band row pitch, rows at s = 0, +-1, +-2 pitches from the lens centre |
| Base_Spk_Depth | `2 mm` | 2.0 | mm | speaker hole depth (= front wall) |
| Base_Bot_HW | `77 mm` | 77.0 | mm | base shell half width at the bottom (on the plate) |
| Base_Side_Ang | `atan(12 mm / 74.5 mm)` | 9.15 | deg | base side lean from vertical (12 over 74.5) |
| Base_Front_Top_Y | `-59 mm` | -59.0 | mm | front slope top edge (y) |
| Base_Front_Ang | `atan(21.1 mm / 74.5 mm)` | 15.813 | deg | front slope lean from vertical (camera looks up by this angle) |
| Base_Top_Back_Y | `52 mm` | 52.0 | mm | top flat back edge = back slope top (y) |
| Base_Back_Y | `148 mm` | 148.0 | mm | base back end (y), clamp side |
| Base_Back_Z | `21 mm` | 21.0 | mm | back slope bottom edge height (z) |
| Deck_Bot_M | `6.8964 mm` | 6.896 | mm | deck bottom edge above the back slope bottom edge, along the slope |
| Deck_Hole_B0 | `8.3440 mm` | 8.344 | mm | last deck hole row above the deck bottom edge |

## 변경 이력

- v1.1 (2026-12-29) 범위 사이의 글자가 취소선으로 보이지 않도록 물결표 표기를 고쳤다.
