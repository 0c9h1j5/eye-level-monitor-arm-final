# D07 장면 구성표 — 눈높이 자동 모니터암

D07 · 장면 구성표 · 작성 최현준 · 검토 최현준 · 상태 초안 · v0.15 · 파일 scenes/desk.xml

> **2026-12-16 안내(확정 사양 미반영):** 아래 구성표는 현재 저장소의 `scenes/desk.xml`과 `models/monitor_arm_v4.xml`(이전 외형 4차: 27인치 5.0 kg, 받침 280 mm, 스텝모터·균형 스프링, 카메라 2대, ToF 1개, J2 ±100°·J5 +14.5°)을 정확히 기술한다. **2026-12-16 확정 사양(C 1단 받침 365×170×100 mm·케이블 숨김, E110 관절, 일체형 24인치 2.8\~3.3 kg·540×323×60 mm 가정, 위 베젤 HDR+3D 깊이 카메라 + 받침 윗면 앞 모서리 카메라 2대 + 모니터 아래 거리 센서 4개 + 관절 힘 센서, 관절 한계 J2 −74°\~+10°·J5 −100°\~+11°)**은 장면·모델 XML에 아직 반영하지 않았다(D03, D06-3).

장면 v0은 움직임 없이 무대만 놓는다. 사람을 따라 움직이기, 인식, 안전 감시 같은 동작 코드는 04 Development 단계부터 만든다.

## 좌표

- 원점은 책상 가운데 바로 아래 바닥이다. 바닥 z = 0, 책상면 z = 0.72 m. D03의 "높이 0 = 책상면"은 장면의 z = 0.72 m다.
- +x는 사용자 기준 오른쪽, +y는 사용자에게서 화면 쪽(D03의 "앞"), +z는 위다.
- 책상 뒤 끝은 y = +0.35 m, 앞 끝은 y = -0.35 m다. 상판(두께 30 mm) 가운데는 z = 0.705 m다. 장면에 벽은 없다(벽 없는 책상이 기본 전제, 2026-12-14 결정. 2026-12-15 승인으로 장면에서 지움).
- 시간 간격(timestep)은 0.002 s다. 500걸음이 1초다.

## 구성표

<table>
<tr><th width="150" align="left">항목</th><th width="730" align="left">내용</th></tr>
<tr><td>로봇 모델</td><td>기준 모델은 <b>외형 4차(exterior v4, 2026-12-11 확정)</b>다(<code>models/monitor_arm_v4.xml</code>, 6축 모니터암: 수직 다관절, 윗팔 385 mm · 아래팔 302 mm · 어깨(J1→J2 축) 0.195 m). 받침 280 mm(클램프 판 포함)가 책상 뒤 가장자리에 물리고 뒤판 바깥면은 y 0.360(책상 뒤끝 0.350)이다. J1 축은 x = 0, y = 0.174, 높이 책상면 위 z = 0.72 m다. 맨 위 몸체 이름 <code>arm_base</code>, 관절 j1~j6에 위치 구동기 6개를 달고 손끝에 모니터를 단다. <b>장면 파일 <code>scenes/desk.xml</code>이 이 4차 모델을 <code>../models/monitor_arm_v4.xml</code>로 불러온다</b>. 모델에는 중력(gravcomp 없음)·균형 스프링 등가(J2·J3)·구동기 한도·센서가 들어 있다(<code>docs/D06-4_drive_sensor_bom_plan.md</code>). 외형 전용 대조 모델 <code>models/monitor_arm_exterior_v4.xml</code>은 같은 기구학이다(시험이 비교). 이유와 값 대조는 <code>docs/D06-3_mechanism.md</code>·<code>docs/reference/exterior_v4_alignment.md</code></td></tr>
<tr><td>작업 물체</td><td>27인치 모니터 1대: 몸체 이름 <code>monitor</code>(<code>monitor_mount</code> 아래), 충돌 형상은 4차 외형 패널 <code>mm_panel</code>(상자 반크기 0.306 × 0.007 × 0.177 m, 즉 612 × 14 × 354 mm)과 뒤 혹 <code>mm_hump</code>(반크기 0.17 × 0.021 × 0.115 m), 5.0 kg(2~7 kg 바꿔 시험, D03 R-15) + 상단 카메라 0.06 kg. 표시점: 화면 가운데(<code>monitor_screen_center</code>), 몸체 모서리 4개(<code>monitor_corner_*</code>)</td></tr>
<tr><td>고정물</td><td>책상 1.50 × 0.70 m, 상판 두께 30 mm. 의자 1(앉는 면 높이 0.45 m. 의자 본체 <code>chair</code>와 등받이 <code>chair_back</code>이 각각 mocap 몸체라 서기 자세에서 의자를 뒤로 빼고 등받이를 바로·기울임 두 자세로 둔다). <b>외형 4차 팔은 책상 뒤 가장자리 뒤로 최대 252 mm(lean 자세) 나온다</b>(sit 172·head_forward 219·stand 28·recline 10 mm, 모델 계산). 장면에는 벽이 없고, 실제 설치에서는 그만큼 책상 뒤 공간을 비운다(D03 R-16). C클램프: 4차 받침(280 mm, 뒤판 바깥면 y 0.360)이 책상 뒤 끝에 물린다. J1(받침 축) 위치는 책상 가운데 x 0, y +0.174 m(+y가 화면 쪽), 높이 책상면 위 z 0.72 m다. 옛 v3의 클램프 표시(<code>clamp_mark</code>·<code>clamp_site</code>, x -0.45)는 없앴다.</td></tr>
<tr><td>책상 위 물건</td><td>아래 표. 4개 모두 <code>freejoint</code>를 가진 몸체이고, geom 가운데는 물건 바닥에서 반높이 위(예: 머그 가운데 z = 0.72 + 0.06 = 0.78 m)</td></tr>
<tr><td>사람 대역</td><td>사람 대역은 1명이고 mocap 몸체 4개로 이뤄진다: <code>person_user</code>(골반·몸통·위팔·아래팔·손), <code>person_user_head</code>(머리·목·눈. 몸통과 따로 움직여 고개만 내미는 자세도 만든다), <code>person_user_thigh</code>(허벅지), <code>person_user_shin</code>(정강이·발. 서기 자세에서 다리를 곧게 펴려고 따로 둔 D07 밖 보조 몸체). 표시점 <code>user_eye</code>(두 눈 가운데, 머리에), <code>user_shoulder_l</code>·<code>user_shoulder_r</code>(몸통에). 장면 전체의 mocap 몸체는 의자 둘을 합해 6개다(keyframe <code>mpos</code>·<code>mquat</code> 순서: <code>chair</code>, <code>chair_back</code>, <code>person_user</code>, <code>person_user_head</code>, <code>person_user_thigh</code>, <code>person_user_shin</code>). R-10 사람 몸 범위는 <code>person_user</code>와 <code>person_user_head</code> 둘이다(머리·몸·팔·손). 다리는 책상 아래라 뺀다(<code>check_scene.py</code>·<code>check_reach.py</code>가 같은 값을 쓴다)</td></tr>
<tr><td>충돌 설정</td><td>접촉은 contype·conaffinity 비트로 가른다(두 geom의 <code>contype &amp; conaffinity</code>를 서로 맞대 0이 아니면 접촉). 월드(책상·물건·의자·바닥)는 기본값 1/1, 모니터암·모니터는 contype 2 / conaffinity 5(월드 1과 사람 4에 부딪히고 팔끼리는 안 부딪힘), 사람 몸 geom은 contype 4 / conaffinity 0(모니터암·모니터에만 접촉이 잡히고 책상·물건·의자와는 안 부딪힘). 눈·눈동자·화면 면·표시용 geom은 접촉 없음(0/0). 접촉이 없는 간격 위반(예: 물건과 20 mm)은 접촉이 아니라 최단 거리로 잰다(D06 인터페이스 ⑥·⑧)</td></tr>
<tr><td>사람 자세(keyframe)</td><td>이름과 순서: 0 <code>sit</code>(앉기, 기본), 1 <code>lean</code>(숙이기), 2 <code>recline</code>(기대기), 3 <code>stand</code>(서기), 4 <code>head_forward</code>(고개 내밀기). 눈·어깨 위치는 아래 표. 앉기를 먼저 확인한 뒤 나머지를 더한다</td></tr>
<tr><td>센서</td><td>카메라 2대(외형 4차): 받침 카메라 <code>cam_base</code>(<code>arm_base</code>에 고정, 회전하지 않음, 위 15°, 가로 110°, fovy 77.55°(16:9 가정, 왜곡 없는 렌즈 가정)), 모니터 위 카메라 <code>cam_monitor</code>(<code>monitor_mount</code>, 아래 7°, 78° × 50°, fovy 50°). 받침 카메라는 sit·lean·recline·head_forward에서 눈 2점·어깨 2점이 시야 안이고(최소 여유 +12.6°), <b>stand의 눈은 시야 밖(-1.1°)</b>이다(<code>scripts/check_basecam.py</code>). 물건 ToF <code>tof_item</code>(뒤 ToF <code>tof_wall</code>은 2026-12-15 R-09 삭제로 모델에서 뺐다)(VESA 판에서 내려온 받침, 앞·아래 45°)는 <code>rangefinder</code>이고 잡음 ±5 mm는 임시다(데이터시트 확인 필요). 관절 엔코더 <code>enc_j1~6</code>(<code>jointpos</code>, 12비트 양자화)와 토크 추정 <code>trq_j1~6</code>(<code>actuatorfrc</code> + 잡음, 한도의 5%는 임시값). 정지 버튼은 입력값. 감지 0.60 s는 현 센서로 미충족(D08 H-02)</td></tr>
<tr><td>무작위로 바꿀 값</td><td>사람 키: 눈 높이 z ±50 mm. 책상 위 물건 위치: x·y 각 ±50 mm, 서로 겹치지 않게, 받침(J1 근처)과 띄우기</td></tr>
</table>

책상 위 물건(처음 위치는 물건 바닥 가운데, 책상면 위)

<table>
<tr><th width="160" align="left">이름</th><th width="330" align="left">모양 · 크기</th><th width="90" align="left">질량</th><th width="300" align="left">처음 위치 x, y (m)</th></tr>
<tr><td><code>item_mug</code></td><td>원기둥 지름 80 · 높이 120 mm</td><td>0.35 kg</td><td>+0.20, +0.10 (모니터 아래 근처)</td></tr>
<tr><td><code>item_laptop</code></td><td>상자 320 × 220 × 20 mm(덮음)</td><td>1.40 kg</td><td>-0.45, +0.03 (J1이 x=0이라 받침 가장자리와 간격은 4차 기준으로 다시 확인 필요)</td></tr>
<tr><td><code>item_speaker</code></td><td>상자 80 × 80 × 150 mm</td><td>0.80 kg</td><td>+0.55, +0.20</td></tr>
<tr><td><code>item_keyboard</code></td><td>상자 440 × 130 × 30 mm</td><td>0.60 kg</td><td>0.00, -0.15</td></tr>
</table>

사람 자세별 위치(x = 0, 단위 m, 장면 좌표)

<table>
<tr><th width="120" align="left">keyframe</th><th width="160" align="left">어깨 가운데 y, z</th><th width="160" align="left">눈 위치 y, z</th><th width="110" align="left">머리 기울기</th><th width="330" align="left">이 자세로 볼 것</th></tr>
<tr><td>0 <code>sit</code></td><td>-0.50, 1.00</td><td>-0.45, 1.20</td><td>0°</td><td>기본 자세, 눈–화면 0.530 m</td></tr>
<tr><td>1 <code>lean</code></td><td>-0.38, 0.95</td><td>-0.31, 1.13</td><td>앞으로 10°</td><td>어깨 앞 120 mm → 자세 변화(R-04). 눈–화면 0.516 m(화면 40 mm 위)</td></tr>
<tr><td>2 <code>recline</code></td><td>-0.758, 0.715</td><td>-0.81, 0.90</td><td>뒤로 32°(몸통 58°)</td><td>어깨 뒤·아래 → 자세 변화, 시선(+32°) 기준으로 맞춘다(시선이 위로 기운 유일한 자세). 눈–화면 0.580 m(옛 650에서 줄임)</td></tr>
<tr><td>3 <code>stand</code></td><td>-0.50, 1.36</td><td>-0.45, 1.56</td><td>0°</td><td>어깨 위 360 mm → 자세 변화. 눈–화면 0.599 m</td></tr>
<tr><td>4 <code>head_forward</code></td><td>-0.50, 1.00</td><td>-0.39, 1.19</td><td>앞으로 15°</td><td>어깨 그대로, 눈만 앞 60 mm → 거북목 알림(R-06). 화면은 옮기지 않는 참고점. 눈–화면 0.507 m</td></tr>
</table>

keyframe에 넣는 값

- 모든 keyframe에 `qpos`(모니터암 관절 6개 + 물건 freejoint 4개), `ctrl`(모니터암 6개, `qpos`의 관절각과 같게), `mpos`·`mquat`(사람 몸통·머리, 의자 등받이)를 모두 적는다.
- 모니터암 관절각은 keyframe마다 다르다(자세별 확정 해, `models/exterior_v4/overrides.json`의 `pose_q_rad`에서 `scripts/make_keyframes.py`가 만든다). 화면 가운데(`monitor_screen_center`)는 sit (x 0, y +0.080, z 1.200), lean (0, +0.206, 1.170), recline (0, −0.318, 1.207), stand (0, +0.149, 1.560), head_forward (0, +0.117, 1.190) m다(`scenes/desk.xml`을 읽어 잰 값).
- 자세별 맞춤 목표(D03 v1.4 · D06-3): 사람 머리(`person_user_head`) 정면 방향(+y 축)이 시선 방향이다. **시선이 위로 향할 때(기대기)만** 목표 = `user_eye + 확정 거리 × 시선 방향`(4차 기대기 580 mm, 시선 +32°), 화면 면은 시선에 수직(시선 각도만큼 기울임). 시선이 수평이거나 아래로 향하는 자세(앉기·서기·숙이기)는 목표 = `user_eye + 확정 거리 수평`(4차: 앉기 530·숙이기 516(화면 40 mm 위)·서기 599 mm)(화면 가운데 높이 = 눈 높이), 화면은 수직. head_forward는 화면을 옮기지 않는 참고점이고 계산만 수평 기준으로 한다.

## 확인 코드 기대값

- `scripts/check_scene.py` 첫 줄 `4 3.15 1 2 5.0`(책상 위 물건 수, 질량 합 kg, 사람 대역 수, 카메라 수(`cam_base`·`cam_monitor` 2대), 모니터 질량 kg). 사람 대역 수는 몸통 `person_user`로 센다.
- 이름: 물건 4개(`item_mug`, `item_laptop`, `item_speaker`, `item_keyboard`, 각각 freejoint), `person_user`, `person_user_head`, `monitor`, 표시점(`user_eye`, `user_shoulder_l`, `user_shoulder_r`, `monitor_screen_center`, `monitor_corner_*` 4개), keyframe 5개(이름·순서 위와 같게), timestep 0.002 s
- 물건 질량 각각 0.35 · 1.40 · 0.80 · 0.60 kg
- MuJoCo 상자 size는 각 변의 절반이다. 모니터 충돌 형상은 4차 패널 `mm_panel` `size="0.3062 0.007 0.1768"`과 뒤 혹 `mm_hump` `size="0.17 0.0208 0.115"`(옛 v3 상자는 `0.3075 0.0275 0.1825`), 머그(원기둥)는 `size="0.04 0.06"`(반지름, 반높이)
- 앉기 자세로 1초(500걸음) 진행하는 동안 물건이 튀지 않고(어느 순간이든 처음 자리에서 1 mm 미만), 모니터 화면 가운데가 2 mm 넘게 처지지 않는다
- 앉기 자세의 간격을 찍는다: 모니터 아래 끝–머그 윗면, 모니터암·모니터–사람(MuJoCo 최단 거리, 사람 몸 범위는 위 표)
- 5개 자세 모두 처음 상태에서 모니터암·모니터가 책상·물건·사람과 접촉하지 않는다(접촉 0개)

## 장면 그림

`uv run python scripts/render_scene.py`로 만든다. 모두 **외형 4차 장면**(`scenes/desk.xml`이 `models/monitor_arm_v4.xml`을 불러옴)에서 그렸다(사람 오른쪽·뒤에서 본 그림, 책상 뒤쪽 위에서 모니터암이 보이게 본 그림, 앉기 자세의 받침 카메라 `cam_base`·모니터 위 카메라 `cam_monitor` 그림).

<table>
<tr><th width="140" align="left">자세</th><th width="370" align="left">사람 쪽에서 본 그림</th><th width="370" align="left">모니터암이 보이는 그림</th></tr>
<tr><td>0 sit</td><td><a href="../../img/generated/render_scene/scene_v0_sit.png">img/generated/render_scene/scene_v0_sit.png</a></td><td><a href="../../img/generated/render_scene/scene_v0_sit_arm.png">img/generated/render_scene/scene_v0_sit_arm.png</a></td></tr>
<tr><td>1 lean</td><td><a href="../../img/generated/render_scene/scene_v0_lean.png">img/generated/render_scene/scene_v0_lean.png</a></td><td><a href="../../img/generated/render_scene/scene_v0_lean_arm.png">img/generated/render_scene/scene_v0_lean_arm.png</a></td></tr>
<tr><td>2 recline</td><td><a href="../../img/generated/render_scene/scene_v0_recline.png">img/generated/render_scene/scene_v0_recline.png</a></td><td><a href="../../img/generated/render_scene/scene_v0_recline_arm.png">img/generated/render_scene/scene_v0_recline_arm.png</a></td></tr>
<tr><td>3 stand</td><td><a href="../../img/generated/render_scene/scene_v0_stand.png">img/generated/render_scene/scene_v0_stand.png</a></td><td><a href="../../img/generated/render_scene/scene_v0_stand_arm.png">img/generated/render_scene/scene_v0_stand_arm.png</a></td></tr>
<tr><td>4 head_forward</td><td><a href="../../img/generated/render_scene/scene_v0_head_forward.png">img/generated/render_scene/scene_v0_head_forward.png</a></td><td><a href="../../img/generated/render_scene/scene_v0_head_forward_arm.png">img/generated/render_scene/scene_v0_head_forward_arm.png</a></td></tr>
</table>

카메라 2대가 앉기 자세에서 본 그림(카메라 위치·각도는 `models/monitor_arm_v4.xml` 그대로다). `cam_base`는 1280×720(수평 110°), `cam_monitor`는 1280×737(78°×50°)로 그렸다.

| 받침 카메라 `cam_base`(위 15°, 수평 110°) | 모니터 위 카메라 `cam_monitor`(아래 7°, 78°×50°) |
|---|---|
| ![받침 카메라 그림](../../img/generated/render_scene/scene_v0_cam_base.png) | ![모니터 위 카메라 그림](../../img/generated/render_scene/scene_v0_cam_monitor.png) |

옛 v3 장면의 모니터 위 웹캠 그림 [img/generated/render_scene/scene_v0_cam_webcam.png](../../img/generated/render_scene/scene_v0_cam_webcam.png)는 이력으로만 남긴다(v3 시점, 외형 4차에는 `cam_webcam`이 없고 `cam_monitor`가 대신한다).

### 자세별 카메라 가시성(`scripts/check_cam_visibility.py`)

5자세마다 두 카메라 시점을 분할 렌더링(픽셀마다 맨 앞 물체)해, 눈 2점과 양쪽 어깨 2점이 화면에 찍히는 자리 둘레 반지름 25 mm 원판을 본다. 점보다 20 mm 넘게 앞에서 사람 몸이 아닌 물체가 맨 앞으로 찍힌 픽셀이 가림이다(점 뒤의 배경·바닥은 가림이 아니다). 화면 안 원판이 절반 미만이면 시야 밖이다. 가림 비율은 원판 픽셀 중 가림 픽셀의 비율이며 대략의 값이다. **카메라 위치는 바꾸지 않고 재기만 했다**(결과가 어긋나도 위치 변경은 별도 결정).

| 카메라 | 자세 | 눈 L | 눈 R | 어깨 L | 어깨 R |
|---|---|---|---|---|---|
| cam_base | sit | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% |
| cam_base | lean | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% |
| cam_base | recline | 보임 · 가림 0% | 보임 · 가림 0% | 가림 36% (item_keyboard_geom) | 가림 36% (item_keyboard_geom) |
| cam_base | stand | 시야 밖 | 시야 밖 | 보임 · 가림 0% | 보임 · 가림 0% |
| cam_base | head_forward | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% |
| cam_monitor | sit | 보임 · 가림 0% | 보임 · 가림 0% | 시야 밖 | 시야 밖 |
| cam_monitor | lean | 보임 · 가림 0% | 보임 · 가림 0% | 시야 밖 | 시야 밖 |
| cam_monitor | recline | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% |
| cam_monitor | stand | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% |
| cam_monitor | head_forward | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% | 보임 · 가림 0% |

- 눈은 두 카메라 모두 5자세에서 가림 없이 보인다. 예외로 `cam_base`는 서기에서 눈이 시야 밖이다(`check_basecam.py`의 640×480 판정과 같은 방향의 결과, 여유각 -1.1°).
- 어깨는 `cam_base`가 기대기에서 키보드에 약 36% 가려지고, `cam_monitor`는 앉기·숙이기에서 어깨가 시야 밖이다.
- 이 표는 시야와 가림만 잰 것이며 눈·어깨 인식 성능이 아니다.

**화면 전체 구조물 비율**(위 눈·어깨 둘레 값과 다른 값이다): 같은 분할 렌더(`scripts/check_cam_visibility.py --frame`)에서 화면 전체 픽셀 중 맨 앞이 팔(받침·링크·손목) 또는 모니터(몸체·VESA 판·모니터 위 카메라 몸체)인 픽셀의 비율이다. 책상·물건·의자·바닥·사람·배경은 구조물로 세지 않고, 카메라가 달린 자기 몸체도 시야에 들어오면 센다.

| 카메라 | 자세 | 팔 | 모니터 | 구조물 합 |
|---|---|---|---|---|
| cam_base | sit | 0.2% | 0.0% | 0.2% |
| cam_base | lean | 0.0% | 0.0% | 0.0% |
| cam_base | recline | 0.3% | 6.2% | 6.5% |
| cam_base | stand | 0.2% | 0.0% | 0.2% |
| cam_base | head_forward | 0.2% | 0.0% | 0.2% |
| cam_monitor | sit | 0.1% | 0.0% | 0.1% |
| cam_monitor | lean | 0.1% | 0.0% | 0.1% |
| cam_monitor | recline | 0.1% | 0.0% | 0.1% |
| cam_monitor | stand | 0.1% | 0.0% | 0.1% |
| cam_monitor | head_forward | 0.1% | 0.0% | 0.1% |

- 구조물이 화면을 가리는 비율은 `cam_base` 기대기(모니터 6.2%)를 빼면 모든 경우 0.3% 이하다.

Blender 재렌더(팔 관절·기둥·ToF 광선·스프링 고리·사람 몸 전체)와 한 장 요약: [D06-4_summary.html](D06-4_summary_history.html), [img/generated/build_scene/blender_v3_grid.png](../../img/generated/build_scene/blender_v3_grid.png)(**v3 시점의 기록**이다. 외형 4차로 다시 렌더하지 않았고 4차 모양과 다르다. 2026-12-15에 삭제한 뒷벽·뒤 ToF 광선이 그려져 있으며 결정으로 다시 그리지 않는다).

모니터암이 움직이는 모습은 `docs/media/generated/demo_motion/demo_motion_back.gif`, `docs/media/generated/demo_motion/demo_motion_arm.gif`(보기용 데모, 판정 아님. 2026-12-15에 벽 없는 장면·외형 4차 자세별 확정 관절각으로 다시 만들었다)에 있다.

## 알아 둘 점

- 장면 v0의 모니터암은 보이기·자세 확인용이다. 모니터를 버티는 힘은 7일차 구동 설계에서 본다(장면에서는 위치 구동기와 중력 보상으로 자세를 지킨다).
- 모니터암 모델은 우리 이전 작업이라 라이선스 문제가 없다. 가져온 원본 파일과 버전 태그를 `scenes/arm/SOURCE.md`에 적는다. 처음 v0에서 썼던 Menagerie UR5e는 너무 커서 바꿨다(이전 저장소 PR 5 기록).
- 팔 모델(`models/`·`scenes/arm/`)은 `<compiler angle="radian" autolimits="true"/>`를 스스로 갖는다. 그래서 `desk.xml` 없이 따로 열어도 관절 범위와 모양이 같다.
- 장면은 외형 4차 팔(`models/monitor_arm_v4.xml`: J1 ±170°, J2 ±100°, J3 ±150°, J4·J6 ±175°, J5 -100°~+14.5°)을 쓴다. keyframe은 `models/exterior_v4/overrides.json` 확정 자세에서 `scripts/make_keyframes.py`가 만든다(`--check`로 대조). 이전 V3 원본·v3 모델은 이력으로 남긴다.
- 줄이기 전 구성표(다른 사람 대역, 클램프 깊이 카메라, 화면 끝 보기 자세)는 브랜치 `day4-scene-full`에 있다.

## 바뀐 기록

- 2026-12-03 로봇 모델 줄: "임시로 쓰는 V3 모니터암(윗팔 450 mm · 앞팔 300 mm · 어깨 높이 180 mm · 손목 띄움 80 mm), 베이스 축 x = -0.25, y = 0.27(클램프 표시 x = -0.25), 모양은 6일차 기구 설계에서 다시 정한다"를 6일차 기구 설계의 v2(베이스 x = -0.45, 손목 뒤 56 mm)가 기준이라고 고쳤다. 장면 파일은 그대로(V3 원본)다.
- 2026-12-03 v0.4 사람 대역 줄: "`person_user`(몸통·위팔·아래팔·손)와 `person_user_head`(머리·목)를 따로 움직이는 mocap 몸체 둘"을 사람 몸체 4개(몸통·머리·허벅지·정강이)와 의자 둘을 합한 mocap 6개, keyframe 배열 순서로 고쳤다(장면 파일은 처음부터 6개였다).
- 2026-12-03 v0.4 센서 줄: "모니터 위 가운데, 사용자 쪽을 봄(fovy 75°)"을 화면 밖 위 테두리 바로 위에서 12° 아래로 숙인 웹캠으로 고쳤다. 이전 위치(화면 안, 수평)에서는 숙이기 자세의 양쪽 어깨가 시야 밖(여유 -0.3°)이었다.
- 2026-12-03 v0.4 물건 표: 노트북 처음 위치 y +0.05를 +0.03으로 옮기고(팔 받침 가장자리와 45 mm → 65 mm), 무작위 조건에 '팔 받침과 띄우기'를 더했다. 이전 값에서는 노트북이 +y로 45 mm 넘게 움직이면 팔 받침과 겹쳤다.
- 2026-12-03 v0.4 충돌 설정 줄을 더했다. 이전에는 팔·모니터가 contype 2 / conaffinity 0이어서 책상·물건을 뚫어도 접촉이 0개였고 사람 몸도 접촉이 안 잡혔다.
- 2026-12-03 v0.4 고정물 줄: C클램프 표시에 J1(팔 받침 축) 위치(y +0.27, z 0.72, 좌우 V3 x -0.25 · v2 x -0.45)를 따로 적었다.
- 2026-12-03 v0.4 로봇 모델 줄: 기준 모델을 6일차 v2에서 손목을 고친 v3(손목→J6 피벗 앞팔 끝 너머 80 mm)로 바꿨다. 장면 파일은 그대로(V3 원본)다. 이유는 `docs/D06-3_mechanism.md`.
- 2026-12-03 v0.5 목표 정의: 자세별 맞춤 목표를 수평 눈높이에서 시선 방향(`person_user_head` +y 축, `눈 + 0.60 m × 시선 방향`, 화면 면 시선 수직) 기준으로 갱신하고, 기대기 행 설명을 시선 +14° 기준에 맞춰 고쳤다.
- 2026-12-03 v0.6 목표 정의: 시선이 위로 향할 때(기대기)만 시선 기준으로 하고, 수평이거나 아래로 향하는 자세(앉기·서기·숙이기)는 수평 기준으로 되돌렸다. 지운 문장: "자세별 맞춤 목표는 시선 방향 기준이다"(모든 자세에 적용되던 표현).
- 2026-12-07 v0.7 (D06-4 PR-B·C): 로봇 모델 줄을 "장면이 v3를 불러온다"로 고치고(x -0.45, 손목 뒤 56 mm), 클램프 표시를 x -0.25 → -0.45로 옮겼다. 센서 줄의 모니터 위 웹캠(`cam_webcam`)을 지우고 베이스 카메라·ToF 2개·엔코더·토크 추정으로 바꿨다. keyframe 관절각은 v3 해(lean·head_forward는 간격을 지키는 최대 거리 해, head_forward는 J2 토크 한도 안의 J1 +1.72 rad 해)다. 지운 문장: "장면 파일은 아직 4일차의 V3 원본을 불러온다", "cam_webcam: 모니터 화면 밖 … 12° 아래로 숙인다", 앉기 자세 웹캠 그림.
- 2026-12-14 외형 4차 정렬(지시): 로봇 모델 줄을 v3(윗팔 450·아래팔 300, x -0.45)에서 외형 4차(385·302, J1 (0, 0.174, 0.72), 받침 280 mm)로, 작업 물체 줄을 4차 충돌 형상으로, 고정물 줄의 클램프 표시를 없애고, 센서 줄을 카메라 2대(받침 위 15°·110°, 모니터 아래 7°·78°×50°)로, 자세 표를 4차 눈 위치·눈–화면 거리(530/516/580/599/507 mm)·기대기 32°로 고쳤다. 지운 문장: "클램프(베이스 축)는 책상 뒤 끝에서 80 mm 안쪽, x = -0.45 m", "베이스 카메라 cam_base: 팔 받침 옆(x -0.15 m)의 짧은 기둥(높이 0.15 m) 위 … fovy 75° … 최소 여유 +17.7°", 기대기 눈 (-0.62, 0.99)·뒤로 14°.
- 2026-12-14 v0.9 결정(벽 없는 책상): 벽을 옵션용으로 표시했다(v0.11에서 삭제).
- 2026-12-15 v0.10 장면 그림 v4 갱신: 5자세 × 2장(`scene_v0_*`)과 앉기 `cam_base` 그림을 외형 4차 장면으로 다시 그리고 `cam_monitor` 앉기 그림을 더했다. 5자세 카메라 가시성 표(`scripts/check_cam_visibility.py`)를 더했다. `scene_v0_cam_webcam.png`는 v3 이력으로 표시, `blender_v3_grid.png`와 `D06-4_summary.html`은 재렌더 없이 v3 시점 기록으로 표시했다. 장면 파일·카메라 위치는 그대로다.
- 2026-12-15 v0.11 승인: 장면에서 `wall_back`(뒷벽 몸체·재질 `wall_mat`)을 지우고(`scenes/desk.xml`) 고정물·충돌 설정·센서·확인 코드 줄의 벽 문구를 정리했다. `view_arm` 그림을 만들 때 벽을 투명하게 하던 처리도 뺐다. 책상 뒤로 팔이 나오는 최대 거리 252 mm를 적었다. 장면 그림 재생성은 v0.13에 적었다.
- 2026-12-15 v0.12 결정: 뒤 ToF `tof_wall` 사이트·센서를 모델에서 뺐다(물건 ToF `tof_item`만 남음).
- 2026-12-15 v0.13 결정: 벽이 없는 장면으로 `scene_v0_*`(5자세 × 2장)와 `demo_motion_{back,arm}.{mp4,gif}`를 다시 만들었다(도달 범위 그림은 D06-3의 `reach_v4.png`로 새로 그렸다)(`render_scene.py`, `demo_motion.py`). `demo_motion.py`는 옛 `monitor_body` geom과 v3용 0.60 m 역기구학 때문에 4차 장면에서 이미 돌지 않았으므로 모니터 충돌 geom(`mm_panel`·`mm_hump`)과 자세별 확정 관절각(keyframe)을 쓰게 고쳤다. `scene_v0_cam_base`·`scene_v0_cam_monitor` 그림은 벽이 안 보여 그대로다. 옛 Blender v3 그림과 D06-4_summary는 v3 시점 기록(벽·뒤 ToF 광선 포함)으로 두었다.
- 2026-12-15 v0.14: 외부 검토 반영: 문서 간 불일치 정리. 확정한 요구·수치는 바꾸지 않았다. keyframe 관절각 설명을 자세별로 다른 값으로, `check_scene.py` 첫 줄을 `4 3.15 1 2 5.0`(카메라 2대)로 고쳤다.
- 2026-12-16 v0.15: 현재 `scenes/desk.xml`·`models/monitor_arm_v4.xml`이 이전 외형 4차 기준이며 2026-12-16 확정 사양(C 1단 받침·E110·일체형 24인치·카메라 3대·거리 센서 4개·J2/J5 한계)은 장면 파일에 아직 미반영임을 맨 앞 안내에 명시했다.

## 2026-12-22 문서 정리 전 본문

문서 정리(작업 판 이름·경위를 본문에서 뺌) 직전의 전체 본문이다. 링크는 원래 자리 기준이라 일부가 열리지 않을 수 있다.

````markdown
# D07 장면 구성표 — 눈높이 자동 모니터암

D07 · 장면 구성표 · 4·6일차 · 작성 최현준(시뮬레이션) · 검토 최현준(PM) · 상태 검토 · v1.4 · 2026-12-22 · 파일 [scenes/desk.xml] (../scenes/desk.xml), [scenes/desk_v14.xml] (../scenes/desk_v14.xml)

4일차 산출물(장면 v0)이며 6일차 기구 설계 뒤 갱신했다. 과정 안내 양식(로봇 모델 · 작업 물체 · 고정물 · 센서 · 무작위로 바꿀 값 · 확인 코드 기대값) 순서로 쓴다. **시험이 쓰는 장면 `scenes/desk.xml`의 팔은 회귀 모델(이전 외형)이다.** 이 장면의 판정은 판단·안전 논리 확인용이고 최종 형상의 도달·간격 판정에는 쓰지 않는다. 최종 외형 모델 v14는 MJCF([models/final/monitor_arm_v14.xml] (../models/final/monitor_arm_v14.xml))와 장면([scenes/desk_v14.xml] (../scenes/desk_v14.xml))을 만들어 자세·충돌·이동 시간·정전 복귀 경로를 형상으로 확인했다([아래] (#최종-외형-v14-mujoco-확인)). 이 장면은 아직 시험에 연결하지 않았다.

## 장면 구성표

회귀 장면(시험용)과 최종안 장면(v14 확인용)을 열로 나눈다.

| 항목 | 회귀 장면 `scenes/desk.xml`(시험용) | 최종안 장면 `scenes/desk_v14.xml`(확인용) |
|---|---|---|
| 좌표 | 책상 가운데 아래 바닥이 원점. 사용자 오른쪽 +x, 화면 쪽 +y, 위쪽 +z. 한 걸음 0.002 s | 같음 |
| 로봇 모델 | 회귀용 6축 팔 [models/monitor_arm_v4.xml] (../models/monitor_arm_v4.xml)(이전 외형 4차) | v14 MJCF [models/final/monitor_arm_v14.xml] (../models/final/monitor_arm_v14.xml). STEP을 형상 변경 없이 메시 19개로 바꿨다. 관절 범위·치수는 [최종 사양] (final_spec.md#4-관절-범위와-쉬는-자세). 질량은 외피 면적 비례 근사(전체 11.067 kg) |
| 작업 물체(화면) | 모니터 몸체 5.0 kg | 612 × 364 × 19 mm, 2.5 kg(STEP 화면 형상) |
| 고정물 | 책상 1.50 × 0.70 m, 상판 0.72 m, 벽 없음, 의자. 물건 4개: 머그컵(반지름 0.04 m·반높이 0.06 m, 0.35 kg), 노트북(0.32 × 0.22 × 0.02 m, 1.40 kg), 스피커(0.08 × 0.08 × 0.15 m, 0.80 kg), 키보드(0.44 × 0.13 × 0.03 m, 0.60 kg) | 같음 + 책상 뒤 걸쇠(걸쇠 안쪽면이 책상 끝에 닿는 설치). 쉬는 자세 받침의 접촉 형상은 없음 |
| 사람 | 사용자 1명(mocap). 앉기·숙임·기대기·서기·고개 내밂 키프레임. 앉은 눈 바닥 위 1.20 m | 같음 |
| 센서 | 카메라 2대(`cam_base`·`cam_monitor`), 거리 센서 1개(`tof_item`), 엔코더 각도 | 화면 위 카메라 1대(`screen_cam`), 그림용 카메라 1대. 화면 아래 거리 센서 4개는 아직 없음 |
| 무작위로 바꿀 값 | 물건 위치 ±0.05 m(제안), 사람 자세 5종, 정지 버튼·PC 단절·정전 주입 시각 | 같음 |
| 확인 코드 기대값 | `uv run python scripts/check_scene.py` 첫 줄 `4 3.15 1 2 5.0`(물건 4개, 물건 질량 3.15 kg, 사람 1명, 카메라 2대, 화면 5.0 kg) | `check_scene.py`는 아직 이 장면에 맞추지 않았다. 열림 확인만 했다(MuJoCo 4.1.0, 몸체 19·메시 19·키프레임 7) |

| 앉기 | 기대기 | 서기 |
|---|---|---|
| ![앉기] (img/generated/render_scene/scene_v0_sit_arm.png) | ![기대기] (img/generated/render_scene/scene_v0_recline_arm.png) | ![서기] (img/generated/render_scene/scene_v0_stand_arm.png) |

*장면 v0 스크린샷. 팔은 회귀 모델이다.*

## 장면에서 확인하는 것

| 장면 요소 | 확인 방법 |
|---|---|
| 사람과 의자 | sit·recline·stand에서 눈 가운데와 양쪽 어깨 위치를 읽고 목표와 비교 |
| 경고 자세 | lean·head_forward에서 화면이 따라가지 않는지 |
| 책상 위 물건 | 물건을 옮겨 목표와 경로를 막고 정지·경고 확인 |
| 사람 접근 | 머리·몸·팔·손과 간격, 접촉 횟수를 전 구간 기록 |
| 전원·연결 | PC 수신 중단, 외장 전원 상실, 동시 상실을 각각 입력 |

## 6일차 갱신에서 바뀐 것과 남은 것

| 항목 | 상태 |
|---|---|
| 화면 질량 | 최종 2.5 kg. 회귀 장면은 이전 모델 값 유지(이전 계산 재현용) |
| 팔 형상·관절 범위 | v14 MJCF 작성(J1 ±170, J2 −35~+20, J3 −164.2~+58.5, J4 −43~+48, J5 ±93, J6 ±92°). 시험 연결은 남음 |
| 쉬는 자세 받침 | v14r에서 쉬는 자세 J4 0°, 화면 아랫면–J1 패드 면 접촉으로 고침(Fusion). MJCF·장면에 패드 접촉과 접촉 스위치 신호를 넣는 일은 남음(현재 MJCF 키프레임은 v14 J4 −43°) |
| 근접 구역 | 화면–책상 40 mm, 화면–받침·기둥 28.52 mm, 화면–팔 23.87 mm 경계를 형상 거리로 재현 필요 |

### 형상으로 확인하지 않은 항목의 확인 자료

v14 MuJoCo 확인에서 다루지 않은 항목은 기존 그림과 계산으로 대신한다.

| 확인할 것 | 자료 | 결과 |
|---|---|---|
| 최종 형상의 쉬는 자세·작업 자세 | [v14 렌더] (D01-1_look_reference.md#최종-외형), MuJoCo 충돌 검사 | 두 자세 부품 간섭 0 |
| 세 자세 도달 | [D06-3 도달 추정 표] (D06-3_mechanism.md#세-자세-도달-추정), [아래 v14 확인] (#최종-외형-v14-mujoco-확인) | 서기 불합격, 앉기 설치 의존, 기대기 합격 |
| 거리 센서 시야·사각지대 | [D06-4 시야 계산] (D06-4_drive_sensor_bom_plan.md#센서-사양과-확인) | 화면 아래 0.32 m 안에서 센서 사이 빈틈 |
| 전력 | [D06-4 전력 예산] (D06-4_drive_sensor_bom_plan.md#전력-예산) | 24 V 4 A급 제안(추정) |

## 최종 외형 v14 MuJoCo 확인

STEP 삼각형 메시로 v14 팔을 만들고 회귀 장면의 책상·의자·물건·사람에 넣었다. 자세는 0.5° 격자에서 R-01(눈–화면 0.50~0.70 m)을 먼저 지키고 R-02 높이 오차를 최소로 하는 후보 중 자기·책상 충돌이 없는 것을 골랐다(J1·J5·J6 = 0, 걸쇠 안쪽면이 책상 끝에 닿는 설치). 충돌은 STEP 메시끼리 정밀 간섭 검사(FCL)로 봤다. 그림·영상은 관절각 재생(운동학)이며 토크·처짐은 보지 않았다. 방법·가정·재현은 [v14 MuJoCo 자료] (reference/final/v14_mujoco.md)에, 수치 원본은 [결과 파일] (reference/final/v14_mujoco_results.json)에 있다.

![최종 외형 v14 MuJoCo 대표 자세] (img/final_v14/mujoco/a_pose_sheet.png)

*대표 자세 시트. 눈 위치는 `scenes/desk.xml` 키프레임이며 선은 눈에서 화면 패널 앞면 가운데까지다. 숙이기·고개 내밂은 경고 자세라 화면이 앉기 자세를 유지한다.*

| 자세 | 관절각 J1~J6 (°) | 눈–화면 | 높이 오차 | 판정 | 충돌 |
|---|---|---:|---:|---|---|
| 앉기 | 0, −35, +47.8, −22.5, 0, 0 | 500 mm | 25.3 mm | 합격(±30) | 없음 |
| 기대기 | 0, +20, −31.7, +36, 0, 0 | 622 mm | 0.0 mm | 합격 | 없음 |
| 서기 | 0, −16, −41.7, +48, 0, 0 | 501 mm | 82.8 mm | **불합격(도달 부족)** | 없음 |
| 숙이기 | 앉기 자세 유지(경고) | 363 mm | 44.7 mm | 화면이 따라가지 않음 | 없음 |
| 고개 내밂 | 앉기 자세 유지(경고) | 440 mm | 15.3 mm | 화면이 따라가지 않음 | 없음 |
| 쉬는 자세(v14) | 0, +20, +56.6, −43, 0, 0 | — | — | 화면–책상 58.3 mm | 없음 |
| 쉬는 자세(v14r, Fusion 값) | 0, +20, +56.6, 0, 0, 0 | — | — | 화면–책상 95.1 mm, 화면 아랫면–패드 면 접촉 | 없음 |

설치는 걸쇠 안쪽면이 책상 끝에 닿는 한 가지다(바깥면은 걸쇠가 상판과 겹쳐 성립하지 않는다). 충돌을 보지 않은 도달 표는 [D06-3] (D06-3_mechanism.md#세-자세-도달-추정)과 같은 값(앉기 0.0/25.3, 서기 80.7/82.8 mm)이 나왔다. 서기 도달 부족은 [D06-3 남은 위험] (D06-3_mechanism.md#남은-위험)에 기록된 그대로다.

| 앉기 (렌더) | 서기 (렌더, 82.8 mm 부족) | 위에서 본 앉기 |
|---|---|---|
| ![앉기 렌더] (img/final_v14/renders/v14_A_sit34_4x3.png) | ![서기 렌더] (img/final_v14/renders/v14_A_stand34_4x3.png) | ![위에서 본 앉기] (img/final_v14/mujoco/d_top_view.png) |

### 자기 충돌과 관절 연동 경계

![자기·책상 충돌 검사] (img/final_v14/mujoco/e_collision_check.png)

72개 한계 조합(J1 0, J2·J3·J4 양끝, J5·J6 양끝과 0)에서 자기 충돌은 **6건**이고 모두 긴 팔(Link1)–화면, J3 +58.5° · J4 +48° · J5 0°(J6 무관)다. Fusion 결과와 같다. 책상 판(1500 × 700 × 30 mm 가정)과의 충돌은 18건이며 대부분 J3 +58.5°에서 J5·J6를 돌린 경우다. 관절 연동 조건의 경계는 J3 +58.5°, J5 0°에서 0.5° 간격으로 찾았다.

| 조건 | 간섭이 없는 범위 | 설계안 |
|---|---|---|
| J2 +20° | J4 ≤ −3.0° | −4° (화면–기둥 2.9 mm, 화면–받침 6.4 mm) |
| J2 −35° | J4 ≤ +5.5° | +4° |
| J4 +48° | \|J5\| ≥ 88°, 또는 J3 ≤ +41° | J5를 0°가 아닌 각도로 돌린 뒤에만 |

설계안은 경계 안쪽이지만 J2 +20°·J4 −4°에서 화면–기둥 틈은 2.9 mm로 작다. 연동 조건은 아직 코드에 없다([D08 H-04] (D08_risk.md#안전-위험)).

### 자세 전환 시간

[R-03] (D03_requirements.md)의 **대표 이동**은 J1~J6 이동량 90·55·80·40·90·90°를 5.0 s에 끝내는 기준 이동이다. 이 이동을 삼각 속도 프로파일로 5 s에 하면 최고 속도·가속이 [관절 한도] (final_spec.md#5-구동)와 같아진다. 실제 자세 사이 이동은 이동량이 달라, 같은 한도 안에서 필요한 최소 시간이 아래와 같다.

| 전환 | 최소 시간 | 병목 | 5 s 안 |
|---|---:|---|---|
| 쉬는 자세 → 앉기 | 5.00 s | J2 22 °/s | 예 (v14r에서도 같음) |
| 앉기 → 기대기 | 7.31 s | J4 16 °/s | 아니오 |
| 앉기 → 서기 | 8.81 s | J4 16 °/s | 아니오 |
| 기대기 → 서기 | 4.05 s | — | 예 |
| 서기 → 쉬는 자세 | 6.14 s (v14 11.38 s) | J3 32 °/s | 아니오 |
| 기대기 → 쉬는 자세 | 5.52 s (v14 9.88 s) | J3 32 °/s | 아니오 |

합격 후보 쌍 전체에서 찾아도 앉기 → 기대기 5.69 s, 앉기 → 서기 8.56 s다. 그래서 **앉기 → 기대기·서기 전환은 승인부터 6.0 s(R-03) 안에 들어오지 못한다.** 설계는 바꾸지 않았고, J4 속도 한도 상향 또는 전환 경로 최적화를 후속 과제로 둔다([D05] (D05_plan.md#프로젝트-위험)). 쉬는 자세 → 앉기는 5.0 s 이동으로 보였다.

![5초 이동 쉬는 자세에서 앉기] (img/final_v14/mujoco/b_move_5s_strip.png)

*쉬는 자세 → 앉기 5.0 s 이동(1 s 간격). 이동량 J2 55° · J3 8.8° · J4 20.5°, 최고 속도 J2 22.0 °/s(한도와 같음) · J3 3.5 · J4 8.2 °/s, 경로 충돌 없음(v14 쉬는 자세 기준 그림). v14r 쉬는 자세(J4 0°)에서는 J4 이동량 22.5°, 최고 9.0 °/s로 바뀌고 5.0 s는 같다. 영상: [mp4] (media/final_v14/move_5s_rest_to_sit.mp4) · [gif] (media/final_v14/move_5s_rest_to_sit.gif)*

### 정전 복귀 경로

![정전 시 쉬는 자세 복귀] (img/final_v14/mujoco/c_power_loss_return.png)

*D06-4의 가장 긴 10 °/s 경로(시작 −69.1, −35, 53, −13, 90, −92°)를 v14 형상에서 재생했다. 그림·영상은 2026-12-22 이전 시간 배분(J4 먼저 내림 6.80 s → J5·J6 0° 9.71 s → 하강 6.80 s → 받침 접근 1 °/s 1.87 s → 안착 유지 1.0 s = 26.18 s)이며, 이 배분은 J6 가속 19.6 °/s²로 한도 14.4를 넘고 받침 접근에 가감속이 없었다. 재생 스크립트는 한도를 지키는 배분으로 고쳤고 그림은 다시 만들지 않았다. 경로 위 자기·책상 충돌 없음, 화면–책상 최소 58.3 mm. 구간 배분과 끝 자세는 이 재현에서 정했고 받침 접촉은 형상에 없다. 영상(3배속): [mp4] (media/final_v14/power_loss_return_x3.mp4) · [gif] (media/final_v14/power_loss_return_x3.gif)*

관절 가속 한도를 지키도록 다시 시간화하고 끝점을 v14r 쉬는 자세(J4 0°)로 하면 계산 모델 G-H1의 시작 자세 230개 가운데 최장은 **27.83 s**로 30 s 안이다([D06-4] (D06-4_drive_sensor_bom_plan.md#정전-복귀-예산-결정-2026-12-22)). 같은 순서(J4 → J5·J6 → 하강)를 재현 규칙(구간마다 10 °/s 사다리꼴, 받침 접근 1.87 s + 유지 1 s)으로 정해 관절 허용 범위 전체에서 충돌 없는 시작 자세 4,141개를 훑으면 최장은 **46.2 s**(시작 0, −35, −164.2, +48, −93, −92°, v14 쉬는 자세 J4 −43° 끝점)로 30 s 기한을 넘는다. v14r 끝점 재계산은 장면 갱신 때 한다. 같은 시작점에서 재현 규칙은 23.96 s, 문서 계산은 27.83 s(이전 26.18 s)라 계산 방식이 달라 절대값은 참고다. 남은 위험과 후속 과제는 [D08] (D08_risk.md#결정-기록-정전-복귀-시작-자세-조건-2026-12-22)에 있다.

## 검토했으나 제외한 안

| 안 | 이유 |
|---|---|
| 받침 윗면 카메라 2대 | 화면 위 일체형 카메라와 화면 아래 거리 센서로 대체 |
| 27인치 4.8 kg 화면 장면 | 범위 밖([D03] (D03_requirements.md#범위-밖wont)) |

## 남은 위험·다음 할 일

- v14 장면을 시험에 연결하고(거리 센서 4개, 받침 접촉 형상, `check_scene.py` 기대값) 서기 도달 부족의 설계 대응을 정하는 것이 가장 큰 남은 일이다([D06-3] (D06-3_mechanism.md#남은-위험)).
- 앉기 → 기대기 7.31 s, 앉기 → 서기 8.81 s로 R-03 6.0 s를 넘는다. J4 속도 한도 상향 또는 전환 경로 최적화를 검토한다.
- 관절 허용 범위 전체에서 시작하는 정전 복귀는 재현 규칙으로 최장 46.2 s다. 30 s 기한은 230개 시작 자세 기준이다([D08] (D08_risk.md#결정-기록-정전-복귀-시작-자세-조건-2026-12-22)).
- 앉기와 숙이기에서 물건을 가리는 센서 시야·사각지대를 재확인한다.

[회귀 모델 자료] (reference/exterior_v4/report.md) · [이전 판과 검토 기록] (reference/history/D07_scene_history.md)

## 바뀐 기록

- v1.4 (2026-12-22) v14r 쉬는 자세(J4 0°, 패드 면 접촉)와 바뀐 전환 시간(서기→쉬기 6.14 s, 기대기→쉬기 5.52 s), 정전 복귀 최장 27.83 s를 적었다. 그림은 v14 그대로.
- v1.3 (2026-12-22) 걸쇠 안쪽면 설치 하나로 고치고 정전 복귀 재생이 이전 시간 배분임과 재시간화 최장 27.16 s를 적었다.
- v1.2 (2026-12-22) 최종 외형 v14 MJCF·장면을 추가하고 MuJoCo 확인 결과(자세·충돌·연동 경계·전환 시간·정전 복귀 경로와 전 범위 최장 46.2 s)와 그림을 넣었다.
- v1.1 (2026-12-22) 회귀 장면과 최종안 장면을 열로 나누고 회귀 장면의 실제 센서·화면 질량과 확인 코드 출력을 적었다.
- v1.0 (2026-12-21) 과정 안내 양식으로 다시 쓰고 최종 모델과 회귀 장면의 차이, 갱신할 항목을 적었다.
- v0.16 (2026-12-17) 장면 구성표에 12월 17일 설계 기준을 반영하고 이전 판을 분리했다.

````
