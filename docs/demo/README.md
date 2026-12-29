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

새 실행은 `uv run python -m eye_level_arm.run --seed 0 --out results/new --logs results/new` 후 같은 폴더를 재생한다. 기본 실행에서는 `logs/results.csv`에 한 행씩 추가하고 `logs/run_0.csv`는 해당 판으로 교체한다. 기본 로그는 시드 0만 보관하며 [실패 네 건](../reference/day11/r14_raw.zip)은 별도 검수 자료다.

### 코드판과 평가 파일

> **기본 실행은 추적 파일을 변경한다. `-dirty` 검사는 실행 시작 시 일부 경로에만 적용된다.**

`--out`만 바꾸면 기본 로그 경로가 유지된다. 기본 실행은 Git 추적 중인 `logs/results.csv`에 행을 추가하며 같은 시드의 상태표를 덮어쓴다. 판이 달라지면 수치가 같아도 revision 열이 달라진다. 반복 비교에는 실행별로 빈 폴더를 만들고 `--out`과 `--logs`를 모두 지정한다. 평가용 결과를 합칠 때는 상세 기록 폴더를 시드별로 나누고 `--logs`만 공통 폴더로 지정한다.

기존 데모의 revision은 커밋만 나타낸다. 28b0e33부터 실행 직전 Git에서 src·config·models·scenes·pyproject.toml·uv.lock의 수정, 스테이징 또는 무시되지 않은 새 파일이 보이면 짧은 커밋 번호에 `-dirty`를 붙인다. Git 조회 실패는 `unknown`이다. 출력·문서 변경은 제외한다. 수정 내용, 실행 중 변경, 설치 환경까지 복원할 수 없으므로 평가 전 깨끗한 판과 잠금 파일을 고정한다.

영상은 계산 장면 관절 로그를 최종 메시 장면에 재생한 것이다. 충돌이나 안전 간격의 증거로 사용하지 않는다. 상세표 R-15는 세 자세 정렬·진입, PC 정지, J2~4 궤적 토크 비율에서 파생한 판정으로 2.5 kg 화면의 실물 하중 시험을 수행하지 않았다.
