# D02-2 개발 환경 명세

D02-2 · 개발 환경 명세 · 1·5일차 · 작성 최현준(개발) · 검토 독립 교차 검토 · 상태 승인 · v1.2 · 2026-12-22

1일차 안내의 "저장소와 환경: 끝난 모습"과 5일차 안내의 개발 환경 명세 공통 양식을 한 문서로 둔다. 버전은 [pyproject.toml](../pyproject.toml)과 [uv.lock](../uv.lock)이 기준이며 이 표는 그 값을 옮긴 것이다.

## 개발 환경 명세

5일차 안내의 세 팀 공통 환경과 이 저장소를 실제로 검증한 환경을 나란히 적는다. 강의실 환경과의 호환은 확인하지 않았다.

| 항목 | 과정 공통 환경(교안) | 이 저장소의 검증 환경 |
|---|---|---|
| 운영 체제 | Windows(강의실 PC) | macOS 27.2, Apple M4 |
| 파이썬 환경 | uv, 강의 예제(vol3)와 같은 pyproject | uv, Python 3.14.9, [pyproject.toml](../pyproject.toml)·[uv.lock](../uv.lock) |
| 시뮬레이터 | MuJoCo 3.17.0(ROS 미사용) | MuJoCo 4.1.0(ROS 미사용) |
| 주요 라이브러리 | NumPy 2.5.4, Matplotlib 3.11.2, SciPy 1.18.1 | NumPy 2.5.5, pytest. Matplotlib·SciPy는 쓰지 않는다. Pillow·imageio-ffmpeg(그림·영상, 개발용) |
| 모델 파일 | MJCF(MuJoCo 3.17 문법) | MJCF(MuJoCo 4.1 문법). 최종 외형은 Fusion 매개변수 모델 v14와 STEP |
| 코드 작성 | 과정에서 정한 도구 | 시험을 먼저 쓰고 구현을 검토한다. 시험 값은 구현 중에 고치지 않는다 |
| 저장소 | GitHub, 팀마다 하나 | GitHub [0c9h1j5/eye-level-monitor-arm-final](https://github.com/0c9h1j5/eye-level-monitor-arm-final) |

## 저장소 폴더

| 폴더 | 들어갈 것 |
|---|---|
| `docs/` | 산출물 문서 D01~D09, [최종 사양 기준표](final_spec.md), [CMF 제안](cmf.md), 그림(`docs/img/`) |
| `config/` | 설정값 `arm.toml`. 코드에 숫자를 박지 않는다 |
| `src/eye_level_arm/` | 감지·판단·행동·안전·기록·연결 층 ([구조 대응표](structure.md)) |
| `tests/` | `unit/`·`fsm/`·`integration/`·`system/` |
| `models/`, `scenes/` | MJCF 모델과 장면 |
| `results/`, `logs/` | 실행 결과. 저장소에 올리지 않는다 |

## 환경을 맞추는 명령

```sh
uv sync
uv run python -c "import sys, mujoco, numpy; print(sys.version.split()[0], mujoco.__version__, numpy.__version__)"
uv run pytest -q
uv run python scripts/check_links.py
```

버전 출력은 순서대로 `3.14.9 4.1.0 2.5.5`다. 장면을 뷰어로 열 때 맥에서는 `uv run mjpython -m mujoco.viewer --mjcf=scenes/desk.xml`을 쓴다.

## 남은 위험·다음 할 일

- 강의실 MuJoCo 3.17.0에서 장면 문법과 시험이 그대로 도는지 확인하지 않았다.
- 최종 외형(v14)의 MJCF 모델은 아직 없다. 현재 장면은 회귀 모델이다([D07](D07_scene.md)).

[이전 판과 검토 기록](reference/history/D02-2_env_history.md)

## 바뀐 기록

- v1.2 (2026-12-22) 최종 공개 저장소 주소로 고쳤다.
- v1.1 (2026-12-22) 5일차 공통 환경 표와 이 저장소 검증 환경을 두 열로 나눴다.
- v1.0 (2026-12-21) 5일차 공통 양식 표와 1일차 저장소 뼈대를 합쳐 다시 썼다.
- v0.3 (2026-12-17) 개발 환경 명세에 12월 17일 설계 기준을 반영하고 이전 판을 분리했다.
