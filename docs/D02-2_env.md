# D02-2 개발 환경 명세

D02-2 · 개발 환경 명세 · 작성 최현준 · v0.3 · 2026-12-17

Python 3.14.9, MuJoCo 4.1.0, NumPy 2.5.5를 사용한다. 기준 환경은 macOS 27.2, Apple M4다. 강의실 Windows 환경에서의 동작은 미확인이다.

[pyproject.toml](../pyproject.toml)과 [uv.lock](../uv.lock)으로 의존성을 관리한다. 저장소 루트에서 아래 명령을 실행한다.

```sh
uv sync
uv run python -c "import sys, mujoco, numpy; print(sys.version.split()[0], mujoco.__version__, numpy.__version__)"
uv run pytest -q
uv run python scripts/check_links.py
```

버전 출력은 순서대로 `3.14.9 4.1.0 2.5.5`다. MJCF 모델은 models/, 장면은 scenes/, 동작 설정은 config/에 둔다.

[이전 판과 검토 기록](reference/history/D02-2_env_history.md)

## 바뀐 기록

- v0.3 (2026-12-17) 개발 환경 명세에 12월 17일 설계 기준을 반영하고 이전 판을 분리했다.
