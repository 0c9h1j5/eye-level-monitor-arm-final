# 시드 0 재생

[통합 기록](../integration.md) · [영상](demo_0.mp4) · [타임라인](timeline_0.png)

저장한 관절각을 사용하므로 시뮬레이션을 다시 돌릴 필요가 없다. Windows PowerShell에서 저장소 또는 재생 묶음을 풀어 아래 순서로 실행한다. Python 3.11 이상과 uv, OpenGL이 필요하다.

```powershell
uv sync --frozen
New-Item -ItemType Directory -Force results/replay
Copy-Item docs/demo/trace.csv, logs/run_0.csv results/replay/
uv run python scripts/demo_replay.py results/replay
uv run python scripts/demo_replay.py results/replay --video
```

첫 실행은 1,201표본과 상태 전이를 대조하고 그림을 쓴다. 두 번째는 960×540, 10 fps H.264 무음 영상 `results/replay/demo_0.mp4`와 10·20·32초 스틸을 만든다. 사람과 의자 자세는 키프레임을 보간하고 눈과 어깨는 기록에 맞춘다. 팔은 매 표본의 실제 관절각을 쓴다. 메시 장면은 시각화와 좌표 대조용이며 충돌·간격의 근거로 쓸 수 없다.

새 실행은 `uv run python -m eye_level_arm.run --seed 0 --out results/new --logs results/new` 후 같은 폴더를 재생한다. 기본 실행에서는 `logs/results.csv`에 한 행씩 추가하고 `logs/run_0.csv`는 해당 판으로 교체한다. 저장소에는 데모 한 판만 둔다.
