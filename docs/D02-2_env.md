# D02-2 개발 환경 명세

D02-2 · 개발 환경 명세 · 1·5일차 · 작성 최현준(개발) · 검토 대기 · 상태 작성 · v2.6 · 2026-12-29

1일차 안내의 "저장소와 환경: 끝난 모습"과 5일차 안내의 개발 환경 명세 공통 양식을 한 문서로 둔다. 버전은 [pyproject.toml](../pyproject.toml)과 [uv.lock](../uv.lock)이 기준이며 이 표는 그 값을 옮긴 것이다.

## 개발 환경 명세

5일차 안내의 세 팀 공통 환경과 이 저장소를 실제로 검증한 환경을 나란히 적는다. 강의실 환경과의 호환은 확인하지 않았다.

| 항목 | 과정 공통 환경(교안) | 이 저장소의 검증 환경 |
|---|---|---|
| 운영 체제 | Windows(강의실 PC) | macOS 27.2, Apple M4 |
| 파이썬 환경 | uv, 강의 예제(vol3)와 같은 pyproject | uv, Python 3.14.9, [pyproject.toml](../pyproject.toml)·[uv.lock](../uv.lock) |
| 시뮬레이터 | MuJoCo 3.17.0(ROS 미사용) | MuJoCo 4.1.0(ROS 미사용) |
| 주요 라이브러리 | NumPy 2.5.4, Matplotlib 3.11.2, SciPy 1.18.1 | NumPy 2.5.5, pytest. SciPy는 정지 토크 탐색에 사용한다(`scripts/search_stop_limits.py`, 개발·분석 의존성). Pillow·imageio-ffmpeg(그림·영상, 개발용) |
| 모델 파일 | MJCF(MuJoCo 3.17 문법) | MJCF(MuJoCo 4.1 문법). 최종 외형은 Fusion 매개변수 모델과 STEP([models/final/](../models/final/README.md)) |
| 코드 작성 | 과정에서 정한 도구 | 시험을 먼저 쓰고 구현을 검토한다. 시험 값은 구현 중에 고치지 않는다 |
| 저장소 | GitHub, 팀마다 하나 | GitHub [0c9h1j5/eye-level-monitor-arm-final](https://github.com/0c9h1j5/eye-level-monitor-arm-final) |

## 저장소 폴더

| 폴더 | 들어갈 것 |
|---|---|
| `docs/` | 산출물 문서 D01~D12-1, [최종 사양 기준표](final_spec.md), [CMF 제안](cmf.md), 그림(`docs/img/`) |
| `config/` | 설정값 `arm.toml`. 코드에 숫자를 박지 않는다 |
| `src/eye_level_arm/` | 감지·판단·행동·안전·기록·연결 층 ([구조 대응표](D10_structure.md)) |
| `tests/` | `unit/`·`fsm/`·`integration/`·`system/` |
| `models/`, `scenes/` | MJCF 모델과 장면 |
| `results/`, `logs/` | 임시 실행 결과는 올리지 않는다. 시드 0, v0.9 평가, 13일차 검산 자료는 재현용으로 보관한다. 추가 실행은 별도 경로에 저장한다. 데모는 `--out`과 `--logs`를 모두 보관본과 다른 경로로 지정한다. `scripts/eval30.py`의 출력 경로는 `--out`으로 아직 없는 폴더를 지정한다. 평가에는 `--logs` 옵션이 없다. |

## 환경을 맞추는 명령

```sh
uv sync
uv run python -c "import sys, mujoco, numpy; print(sys.version.split()[0], mujoco.__version__, numpy.__version__)"
uv run pytest -q
uv run python scripts/check_links.py
```

버전 출력은 순서대로 `3.14.9 4.1.0 2.5.5`다. 장면을 뷰어로 열 때 맥에서는 `uv run mjpython -m mujoco.viewer --mjcf=scenes/desk.xml`을 쓴다.

## 남은 확인 항목

전체 목록은 [최종 사양 9절](final_spec.md#9-남은-위험과-확인-항목)에 있다.

- 강의실 MuJoCo 3.17.0에서 장면 문법과 시험이 그대로 도는지 확인하지 않았다.
- 전이 시험에는 모의 관측을 넣는다. 11일차에는 최소 장면에서 눈·어깨 위치로 제어했고 12일차에는 최종 장면에 관절 기록을 재생해 간격을 쟀다. 회귀 장면은 이전 계산과 비교할 때 쓴다. [장면 비교](D07_scene.md)

## 변경 이력

- v2.6 (2026-12-29) [공개 전 검수와 재시험](D13_checks.md)에 맞춰 13일차 보관 기록을 명시했다.

- v2.5 (2026-12-29) 데모와 30판 평가의 로그 경로 옵션을 구분했다.

- v2.4 (2026-12-29) 장면별 시험 범위와 재현용 로그 보관 조건을 정리했다.

- v2.3 (2026-12-28) 최종 높이 장면의 시험 범위를 구분했다.
- v2.2 (2026-12-28) [1~9일차 개정 내용](reference/history/revision_20261228.md) 반영.

- v2.1 (2026-12-22) 최종 외형 확인용 MJCF를 최종 형상으로 바꾼 것을 반영했다.
- v2.0 (2026-12-22) 문서 정리: 작업 판 이름과 값의 변천을 본문에서 빼고 최종 값과 [최종 사양 기준표](final_spec.md) 링크로 맞췄다.

<details>
<summary>정리 전 판 (v0.1~v1.2)</summary>

- v1.2 (2026-12-22) 공개 저장소 주소를 갱신했다.
- v1.1 (2026-12-22) 공통 환경과 실제 검증 환경을 두 열로 나눴다.
- v1.0 (2026-12-21) 공통 개발 환경과 저장소 구조를 한 문서에 모았다.
- v0.3 (2026-12-17) 개발 환경의 이전 판을 따로 보관했다. 이번 정리로 달라진 패키지나 버전은 기록에서 확인되지 않는다.
- v0.2 (2026-12-03) 강의실 Windows PC의 MuJoCo 3.17.0에서는 확인하지 않았다고 밝혔다.
- v0.1 (2026-12-03) 설계와 시험을 재현할 수 있게 개발 환경을 기록했다.

</details>

- 이전 판과 바뀐 기록은 [기록](reference/history/D02-2_env_history.md)에 있다.
