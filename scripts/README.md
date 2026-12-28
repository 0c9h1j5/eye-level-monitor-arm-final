# scripts 안내

어떤 스크립트가 어떤 그림을 만드는지 정리한 표다.

## 최종 모델 렌더

- [scene_figures.py](final/scene_figures.py)는 [최종 장면](../scenes/desk_final.xml)과 [측정값](../docs/reference/final/measure.json)으로 [자세·시야 그림 18장](../docs/img/final/scene/)을 만든다. 시야의 파랑과 주황은 보임과 가림을 나타낸다.
- [mj_render.py](final/mj_render.py)는 같은 장면과 [별도 분석 결과](../docs/reference/final/mujoco.md#재현)로 이동·간섭 그림과 영상을 만든다. 도표와 진행 막대는 흑백이고 주황은 충돌 부위를 표시한다.
- [blender_render.py](final/blender_render.py)는 STEP에서 만든 모델 좌표계 메시(mm)와 분석 결과를 받아 검토용 구도를 렌더한다. 부품별 재질은 [최종 MJCF](../models/final/monitor_arm.xml)를 따른다. 그래파이트·실버 배색 9개 구도를 각각 16:9와 4:3으로 출력한다. 옛 필터 `B_front34`와 `B_side`는 각각 `A_front34`와 `A_side`로 처리하며 파일명도 A로 통일한다. [외형 사진 8장](../docs/img/final/portfolio/)과 발표 영상은 별도의 스튜디오·영상 장면에서 제작했다.

화면은 외장과 별도로 표현한다. Blender 검토 렌더는 기존 화면색 `#060708`을 쓰고 MuJoCo는 기존 RGBA `0.035 0.037 0.04 1`을 쓴다. 현재 외형 8장은 어두운 화면으로 렌더했다. 42쪽 발표 자료와 영상은 흑백 외장 당시의 기록이다.

## 이전 설계와 회귀 시험용 그림·영상

| 스크립트 | 만드는 것 | 두는 자리 |
|---|---|---|
| `scripts/render_scene.py` | 장면 그림 `scene_v0_*.png` 13장 | `docs/img/generated/render_scene/` |
| `scripts/plot_reach.py` | 닿는 범위 그림 `reach_v4.png` | `docs/img/generated/plot_reach/` |
| `scripts/demo_motion.py` | 데모 영상·GIF `demo_motion_{back,arm}.{mp4,gif}` 4개 | `docs/media/generated/demo_motion/` |
| `blender/build_scene.py` | v3 렌더 `blender_v3_*.png` 15장과 모음 `blender_v3_grid.png` | `docs/img/generated/build_scene/` |
| `blender/build_scene_look.py` | 외형 렌더 `blender_look_*.png` 15장과 모음·비교판 2장 | `docs/img/generated/build_scene_look/` |

- `docs/img/generated/plot_reach/reach_v1_v3.png`는 옛 `plot_reach.py` 판이 만든 이력 그림이다. 지금 스크립트로는 다시 만들지 않는다.
- `docs/img/generated/render_scene/scene_v0_cam_webcam.png`는 옛 장면의 `cam_webcam` 그림으로, 지금 `render_scene.py`는 만들지 않고 이력으로 둔다.
- 손으로 만든 도식·캡처·사진은 `docs/img/manual/`에 둔다. 지금 이 폴더에는 아직 없다.

## 그 밖의 스크립트

STEP·충돌 검사 스크립트(`scripts/final/` 일부)는 trimesh·python-fcl·OCP가 필요하고 이 패키지들은 `pyproject.toml`에 없다(저장소 밖 환경에서 실행). `build_mjcf.py`는 최종 높이 MJCF·장면을 저장소 배치로 쓰고 질량은 `models/final/mass_estimate.json` 값을 그대로 쓴다. `measure_scene.py`는 세 자세와 시야를 재고 `scene_figures.py`는 그림을 만든다. 탐색 스크립트는 `uv run --group analysis`(scipy)로 실행한다.

| 스크립트 | 하는 일 |
|---|---|
| `check_scene.py` | 장면이 열리는지와 사람 몸 범위를 확인해 출력한다 |
| `check_reach.py` | 닿는 범위와 간격 조건을 계산해 출력한다 (`plot_reach.py`가 이 계산을 쓴다, 회귀 모델) |
| `check_reach_final.py` | 최종 외형 모델 v14의 앉기·기대기·서기 도달을 옆면 사슬로 추정해 출력한다 |
| `check_paths.py` | 이동 경로의 간격과 일찍 감지를 계산해 출력한다 |
| `check_torque.py` | 구동 토크와 70% 규칙을 계산해 출력한다 |
| `check_torque_paths.py` | 전환 경로 전체의 토크를 계산해 출력한다 |
| `check_gas_spring.py` | J2·J3 가스 스프링 보상을 계산해 출력한다 |
| `check_clamp.py` | 클램프 당김력과 넘어짐 여유를 계산해 출력한다 |
| `search_stop_limits.py` | 150 ms 정지의 J2~J4 토크 비율을 모든 도달 상태에서 탐색하고 축별 속도 비율을 찾는다(`uv run --group analysis`, scipy 필요) |
| `check_block_wait.py` | 정전 하강 중 막혀 버틸 수 있는 시간(보조전원 4S6P, 230경로)을 계산한다 |
| `check_stop_decel.py` | 정지 감속 50·100·150·200 ms의 J2~J4 토크, 걸쇠 하중, 화면 모서리 정지 거리, 기준 자세 J2 정적 토크를 계산해 출력한다(최종 외형 질량) |
| `check_j2_soft_limit.py` | J2 소프트 한계와 이동 경로의 틈을 계산해 출력한다 |
| `check_fk_dh.py` | DH 표 정기구학과 모델이 같은지 출력한다 |
| `check_basecam.py` | 받침 카메라 시야와 ToF 값을 계산해 출력한다 |
| `check_base_lens.py` | 최종 확인 장면에서 받침 앞 카메라·화면 위 카메라가 쉬는 자세의 사람과 화면 밑 물건을 보는지 광선으로 확인한다 |
| `check_cam_visibility.py` | 카메라 가시성 비율을 계산해 출력한다 |
| `check_webcam.py` | 옛 웹캠 시야를 계산해 출력한다 (4차 장면에는 없다) |
| `check_links.py` | 문서의 상대 링크가 열리는지 검사한다 (파일을 만들지 않는다) |
| `recline_leave.py` | 기대기에서 출발하는 후퇴 자세 값을 정의한다 (다른 확인 코드가 가져다 쓴다) |
| `make_keyframes.py` | `scenes/desk.xml`의 keyframe 5개를 확정 자세로 다시 쓴다 |
| `export_blender.py` | Blender 입력용 자세별 geom 값을 `blender/scene_v3_poses.json`으로 저장한다 |
| `export_look.py` | 외형 모델용 몸체 좌표와 도달 수치를 `blender/look_frames.json`으로 저장한다 |
| `v2_candidates.py` | v2 후보 모델을 임시로 만들어 비교해 출력한다 |
| `v3_candidates.py` | v3 후보 모델을 임시로 만들어 비교해 출력한다 |

코드를 실행하면서 생기는 결과(csv·로그·임시 그림)는 `results/`와 `logs/`에만 쓰고 저장소에 올리지 않는다. 문서에 쓰는 그림만 위 표의 자리로 복사해 올린다.
