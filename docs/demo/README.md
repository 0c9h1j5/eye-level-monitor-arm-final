# 시드 0 재생

[통합 기록](../integration.md) · [영상](demo_0.mp4) · [타임라인](timeline_0.png)

## 발표 영상 편집

기존 960×540 무음 영상을 1280×720으로 확대하고 [상태 이름](../D06-5_behavior.md)과 [추적표](trace.csv)의 시각·상태·눈–화면 거리를 표시했다. 10 fps에서 75.0초까지 750프레임을 썼다. 시뮬레이션을 다시 실행하지 않았다. 타임라인은 [상태 전이](../../logs/run_0.csv)와 추적표의 120초 전체를 보여 준다.

| 자막 근거 | 표시 시작 시각 (각 2.5초) |
|---|---|
| [손 신호](events.jsonl)와 직전 상태 | “손바닥” 1.0초·51.0초, “손바닥, 정지 풀림” 43.5초 |
| 추적표 자세 변화 | 기댐 12.0초·46.0초, 일어섬 25.0초, 다시 앉음 38.0초 |
| 추적표 버튼·연결 | 정지 입력 42.0초, PC 끊김 53.0초 (S6 전이는 53.4초) |
| [R-18 도착 판정](score.csv) | 쉬는 자세 도착 71.3초 (연결 끊김 후 18.3초), 이후 3.7초 더 재생 |

저장소 루트에서 다음 명령으로 원본을 꺼내 [발표본 편집](../../scripts/demo_edit.py)만 재현한다. macOS는 Apple SD Gothic Neo, Windows는 맑은 고딕 굵게를 쓴다.

```sh
uv run python -c "import pathlib, subprocess; p=pathlib.Path('results/original.mp4'); p.parent.mkdir(exist_ok=True); p.write_bytes(subprocess.check_output(['git','show','ed313a5:docs/demo/demo_0.mp4']))"
uv run python scripts/demo_edit.py results/original.mp4 results/edited
```

## 실행 이력

**원실행과 표시 변경** 시드 0 영상·상태·관절·사건과 결과표의 revision은 원실행 `1635699`에 해당한다. 현재 영상의 장면은 이 원본을 확대해 사용했다. `12faa24`로 재실행해 로그와 측정값을 대조하고 [상세 판정표](score.csv)의 R-22 행만 현재 표기로 교체했다. 충돌 수는 공란이고 판정은 그대로 미판정이다. [한 판 결과표](../../logs/results.csv)에는 현재 형식의 다섯 열만 덧붙였다. 원본 두 표는 `git show 9af1712:docs/demo/score.csv`와 `git show 9af1712:logs/results.csv`로 확인할 수 있다.

## 원실행 장면 재생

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

12일차 집계는 열 이름으로 읽는다. 기존 열의 순서와 `passed`는 유지했다. 구형 결과표에 새 형식을 섞지 않도록 헤더가 다르면 출력 파일을 건드리기 전에 중단한다. 새 폴더에서 시작한다.

| 추가 열 | 해석 |
|---|---|
| scope | demo_only. 전체 안전 판정은 제공하지 않는다. |
| scored_requirements | passed 집계 대상. R-01~03·11·12·14·15·18의 대본 검사만 포함하며 쉬기 출발 시간은 참고다. 대상 판정 중 불합격·미판정이 있으면 0이다. |
| unjudged | 상세표에 미판정으로 기록된 요구 번호를 세로줄로 구분한다. 시드 0은 R-06·08·10·13·19·22다. 전체 요구사항에서 빠진 모든 항목을 뜻하지 않는다. |
| collision_count / collision_verdict | 미측정이면 공란 / 미판정. 공란을 0건으로 집계하지 않는다. |

기존 데모의 revision은 커밋만 나타낸다. 28b0e33부터 실행 직전 Git에서 src·config·models·scenes·pyproject.toml·uv.lock의 수정, 스테이징 또는 무시되지 않은 새 파일이 보이면 짧은 커밋 번호에 `-dirty`를 붙인다. Git 조회 실패는 `unknown`이다. 출력·문서 변경은 제외한다. 수정 내용, 실행 중 변경, 설치 환경까지 복원할 수 없으므로 평가 전 깨끗한 판과 잠금 파일을 고정한다.

영상은 계산 장면 관절 로그를 최종 메시 장면에 재생한 것이다. 충돌이나 안전 간격의 증거로 사용하지 않는다. 상세표 R-15는 세 자세 정렬·진입, PC 정지, J2~4 궤적 토크 비율에서 파생한 판정으로 2.5 kg 화면의 실물 하중 시험을 수행하지 않았다.

## 통합 시험과 판정 범위

11일차 · 04 Development · 개발·시뮬레이션 작성 · QA 검토 대기 · 통합 기록 v1.3 기준 · 2026-12-29 · 영상·원실행 `1635699` · 결과표 형식·재실행 `12faa24` · MuJoCo 4.1.0

**시드 0의 passed=1은 데모 채점 항목만 통과했다는 뜻이다.** 충돌 수는 미측정·미판정으로 공란이다. 전체 안전 적합 여부는 확인하지 않았다. [무음 영상](demo_0.mp4) · [상태](../../logs/run_0.csv) · [한 판 결과](../../logs/results.csv) · [상세 판정](score.csv) · [사건](events.jsonl) · [관절·거리](trace.csv)

| 순서 | 저장소 루트에서 실행 | 실제 결과 |
|---|---|---|
| 1 장면과 센서 | `uv run pytest -qs tests/integration/test_demo_steps.py::test_demo_sensor` | 받침 기준 눈 Y/Z −760.78/483.92 mm, 왼쪽 어깨 −811.38/283.67 mm |
| 2 이동 | `uv run pytest -qs tests/integration/test_demo_steps.py::test_demo_move` | 6 s 후 거리 0.5890 m, 오차 +8.42 mm, 기울기 4° |
| 3 FSM 한 동작 | `uv run python -m eye_level_arm.run --first --out results/first --logs results/first` | 0/0.5/1/5.76 s에 S1→S2→S3→S1. 첫 맞춤만 재생하므로 전체 판정 대상 밖. I-01은 `uv run pytest -q tests/system/test_run.py -k after_alignment`로 확인, 8 s 숙임 후 11 s에 한 번 경고 |
| 4 안전·기록 | `uv run python -m eye_level_arm.run --seed 0 --out results/new --logs results/new` | 120 s, 초기 포함 14행. PC 정지 0.5 s, 43.5 s에 손바닥으로 정지 해제, 43.502 s에 재제안, 51 s에 두 번째 손바닥으로 이동 승인, 단절 후 정지 0.8 s·쉬기 18.3 s, 토크 비율 최대 0.722 |

앉기·기대기·서기 순으로 최초 진입 3.8(쉬기 출발 참고)·3.9·3.5 s, 거리 589.0·650.7·544.4 mm, 기준선 +8.42·−0.12·−17.24 mm, 면 오차 4·0·7°. 기대기는 13.5 s 정착 후 14.5 s 요청, 일어서기는 25 s 시작 후 25.1 s 저장 목표 요청, 27.866 s 보정 계획. 세 자세 모두 1 s 유지를 확인했고, 6 s 기한은 기대기와 서기에만 적용했다.

그림은 10 Hz 거리와 2 ms 전이표를 겹쳤다. 43.500~43.502 s의 S1은 그림 한 픽셀보다 짧다. 15번 색 `desk_final.xml`에서 받침 원점 (0, 215.98, 714.50) mm를 빼고 1,201개 표본의 J1~6 위치를 대조했다. 최대 차 0.00000000 mm, 눈–패널 거리 차 0.049785 mm(기록 반올림), 상태 불일치 0건. 관절 로그 재생은 충돌·간격 검증에 쓸 수 없다. 각도 기록은 소수 3자리에서 8자리로 늘렸다. 변경 전 재생 거리 차는 0.051422 mm였다.

**재현과 남은 일** 0은 D07 기준과 기존 1.5 s 전환을 쓴다. 그 외는 D07 격자 안에서 자세별 눈·어깨 Y/Z를 함께 ±20 mm 이동하고 10 Hz 기준 시작과 소요 시간을 각각 ±3표본 바꾼다. 모든 시드에 축별 ±0.5 mm 균등 잡음을 주고 어깨 이동 3 mm/표본으로 흔들림을 구분한다. 시간·잡음은 실측 전 가정이다. 같은 판의 시드 0 두 실행은 상태·결과·추적·사건 파일이 동일했다. 독립 검수 0~13 중 **4건 실패**. 서기 면 오차는 7번 13.7646°, 9번 14.2384°, 11번 14.2647°, 13번 14.4610°로 모두 10°를 넘었다. [결과 원행](../reference/day11/r14_results.csv) · [원로그 ZIP](../reference/day11/r14_raw.zip) · [재현 명령·측정값](../dev_log.md#12월-29일--11일차-독립-검수-후-재현)

**판정 범위** 저장 목표 STORED는 시드 0 서기 눈 (0, −0.80789, 0.84553) m와 같아 이 데모로 목적지 추정 능력을 확인할 수 없다. 모든 시드의 실제 서기 위치가 이 사전값에서 Y·Z축별 ±20 mm 이내다. 서기 정답을 바꿔도 등록값으로 출발해 관측으로 보정한 사례는 시드 11 한 건이다. 다른 시드나 임의 목적지의 독립성까지 확인하지 않았다. 12일차에는 같은 순서의 등록값 기반 추종·보정에 한해 재사용한다. R-15는 정렬·진입·정지·계산 토크에서 파생한 판정이며 2.5 kg 실물 시험은 생략했다. 6.001초 초과 판정은 합성 기록으로 시험했다. 기본 실행은 추적 결과표에 추가한다. `-dirty`는 시작 시 일부 경로만 검사한다.
