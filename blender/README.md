# 이전 Blender 장면 — 모니터암 v3와 외형 v4

작성 최현준

이 폴더는 초기 설계와 회귀 시험을 기록한 곳이다. 아래 재질은 당시 부품과 센서 광선을 구분하는 표시색이다. 최종 제품의 [그래파이트·실버 배색](../docs/cmf.md#최종-색)과 [최종 모델 렌더 경로](../scripts/README.md#최종-모델-렌더)는 별도로 관리한다.

MuJoCo 기준 모델(`models/monitor_arm_v3.xml`)과 장면(`scenes/desk.xml`, `scenes/monitor.xml`)의 치수·위치를 그대로 옮겨 만든 Blender 5.3 장면과 렌더다. 좌표계는 MuJoCo와 같다(+z 위, 단위 m).

## v3 장면 만드는 법

```bash
uv run python scripts/export_blender.py
/opt/homebrew/bin/blender -b -P blender/build_scene.py
```

- 첫 줄: MuJoCo 4.1.0으로 `scenes/desk.xml` + `models/monitor_arm_v3.xml`을 불러 `scripts/check_reach.py`와 같은 계산으로 5개 자세의 간격 지키는 최대 거리 해를 풀고, 모든 geom의 위치·자세·크기·종류를 `blender/scene_v3_poses.json`에 저장한다.
- 둘째 줄: JSON을 읽어 `blender/monitor_arm_v3.blend`를 만들고, EEVEE(1280×720)로 자세 5개 × 3개 각도(`side`, `persp`, `close`) 15장과 모음 그림(`persp`·`side`)(`docs/img/generated/build_scene/blender_v3_grid.png`)을 렌더한다. 렌더 없이 `.blend`만 만들려면 뒤에 `-- --no-render`를 붙인다.

## 파일 설명

| 파일 | 설명 |
| --- | --- |
| `scripts/export_blender.py` | MuJoCo에서 5개 자세의 v3 관절각과 전체 geom(55개) 변환·치수를 JSON으로 추출하는 스크립트 |
| `blender/scene_v3_poses.json` | 자세 5개(`sit`, `lean`, `recline`, `stand`, `head_forward`)별 관절각·간격·모든 geom의 위치·회전행렬·크기 |
| `blender/build_scene.py` | JSON으로 Blender 장면을 생성·저장하고 EEVEE 렌더 10장과 그리드 1장을 출력하는 스크립트 |
| `blender/monitor_arm_v3.blend` | 완성된 Blender 장면 파일(프레임 1~5에 자세 5개를 상수 보간 키프레임·타임라인 마커로 배치) |
| `docs/img/generated/build_scene/blender_v3_<자세>_{side,persp}.png` | 자세 5개 × 옆(`+x` 쪽)·비스듬히(앞 왼쪽 위) 렌더 10장(1280×720, EEVEE) |
| `docs/img/generated/build_scene/blender_v3_grid.png` | 5개 자세의 `persp`·`side` 렌더를 한 장에 모은 비교 그림(v3 시점의 기록, 외형 4차로 다시 렌더하지 않았다) |

## 장면 구성과 자세(프레임 1~5)

`blender blender/monitor_arm_v3.blend`로 열고 타임라인 1~5 프레임을 옮기면 자세 5개를 차례로 볼 수 있다. 각 자세는 `scripts/check_reach.py models/monitor_arm_v3.xml`이 목표 기준(시선이 위로 기울 때만 시선 방향·화면 면 시선 수직, 그 밖에는 수평·화면 수직)으로 찾는 간격 지키는 최대 눈–화면 거리 해다. head_forward는 화면을 옮기지 않는 참고점(수평 기준 계산)이다.

- 프레임 1 `sit`: 수평 기준, 시선 0.0°, 눈–화면 0.600 m (닿음)
- 프레임 2 `lean`: 수평 기준, 시선 -10.0°, 눈–화면 0.505 m (R-09 31.3 mm)
- 프레임 3 `recline`: 시선 기준, 시선 +14.0°, 눈–화면 0.600 m (닿음, 화면 법선 -14.0°, R-08 127.6 mm)
- 프레임 4 `stand`: 수평 기준, 시선 0.0°, 눈–화면 0.600 m (닿음)
- 프레임 5 `head_forward`: 참고점(수평 기준), 시선 -15.0°, 눈–화면 0.586 m (R-09 30.1 mm)

재질은 구분용 단순 재질로 넣었다(책상 나무색, 팔 짙은 회색, 모니터 검정·화면 파랑, 센서(카메라 기둥·ToF 받침) 청록, 균형 스프링 고리 주황, ToF 광선 하늘색·노랑, 사람 반투명). `scenes/desk.xml`의 `clamp_mark`(x = -0.45 m)도 장면 XML 값 그대로 들어 있고 v3 팔 받침 중심과 같은 x = -0.45 m, y = 0.27 m다. D06-4 PR-C부터 MuJoCo geom에 없는 표시물(ToF 광선 2개·끝점, 베이스 카메라 원뿔, J2·J3 균형 스프링 고리)을 `Sensors` 컬렉션에 더했다. head_forward는 J1 +1.72 rad 해다. 한 장 요약은 `docs/D06-4_summary.html`.

## 외형 전용 모델 v4 (2026-12-09 결정, D01-1)

공개된 경쟁 제품 사진을 보고 만든 **우리 추정** 외형(흰색·은색 가는 링크, 원통 관절 덮개, 얇은 모니터)이다. 로고·제품 이름 없음. 충돌·관절·질량은 v3(`models/monitor_arm_v3.xml`)이 그대로이고 이 모델은 Blender에서 몸체 좌표계에 붙는 겉모습뿐이다.

```bash
uv run python scripts/export_look.py
/opt/homebrew/bin/blender -b -P blender/build_scene_look.py
```

- `blender/look_frames.json`: 5자세 몸체 좌표(MuJoCo로 계산)와 도달 거리 수치.
- `blender/monitor_arm_look_v4.blend`, `blender/export/monitor_arm_look_v4_sit.{glb,obj}`.
- `docs/img/generated/build_scene_look/blender_look_<자세>_{side,persp,close}.png` 15장, `blender_look_grid.png`, `blender_look_compare.png`(v3 | v4 | 공개 참고 정보, 경쟁사 사진은 넣지 않음).

