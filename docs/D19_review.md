# D19. Windows 재현과 판정

[결과 화면](review/index.html) · [발표 보강본](review/slides.html) · [대본](review/script.md) · [기록](../logs/v110)

## 범위와 전용 환경

기준판의 Tracking.update에 서기 등록값이 비어 있을 때의 분기 두 곳을 추가했다. 기존 등록값이 있는 대본과 평가 규칙은 유지했다. 이전 판본 `3446528cade3fb57a394ffa682d639e2341e0d72`에서 기존 907개와 두 60판을 Windows 전용 환경으로 다시 실행했다. [파일 목록](../logs/v110/final3446528/manifest)의 소스, 시험, 모델, 설정 등 369개 파일이 해당 커밋의 Git 객체와 일치했다. 아래 명령은 현재 체크아웃의 실행 파일을 추출한다. Windows 전용 폴더에는 Git 이력이 없어 기존 대본의 revision은 unknown이다.

```sh
git archive -o results/review-code.tar HEAD -- src tests models config scenes scripts requirements-review.txt pyproject.toml uv.lock
```

Windows x64의 프로젝트 전용 폴더에서 실행했다. 전용 Python 3.12.14, MuJoCo 4.1.0, NumPy 2.5.5, SciPy 1.18.1, MediaPipe 0.10.32, OpenCV contrib 4.13.0.92를 사용했다. [고정 버전](../requirements-review.txt)과 [uv.lock](../uv.lock)을 사용한다. 시험 당시 버전과 현재 패키지 메타데이터는 구분한다. 새 Windows 전용 복사본에서 PowerShell로 실행한다.

```powershell
.\scripts\review_windows.ps1
```

이 스크립트는 전용 가상 환경과 캐시를 만들고 필요한 모델, 사진, 영상을 [출처 목록](D14_review.md)에서 받는다. 이미 가상 환경이 있거나 60판 결과 폴더가 있으면 덮어쓰지 않는다. 기능별로 다시 실행할 때는 아래처럼 환경을 지정한다. 새 결과 폴더에서 평가해야 하며 기존 ZIP을 지우지 않는다.

```powershell
$env:PYTHONPATH = "$PWD\src"
$env:PYTHONUTF8 = "1"
$env:MPLCONFIGDIR = "$PWD\results\mpl"
$env:OPENBLAS_NUM_THREADS = "1"
$env:TEMP = $env:TMP = "$PWD\results\tmp"
New-Item -ItemType Directory -Force $env:TEMP | Out-Null
$p = ".\.venv\Scripts\python.exe"
& $p scripts/review_assets.py
& $p scripts/review_calibrate.py
& $p scripts/review_composite.py --initial
& $p scripts/review_composite.py
& $p scripts/review_replay.py results/assets/composite.avi results/assets/composite --tiled
& $p scripts/review_video.py
& $p scripts/review_actions.py
& $p scripts/review_trials.py
& $p -m pytest -q tests/integration/test_v110.py tests/integration/test_v110_replay.py tests/integration/test_retest.py
& $p -m pytest -n 4 -q --durations=10
& $p scripts/eval30.py --day13 --jobs 4 --out results/basic
& $p scripts/eval30.py --day13 --sit-stand --jobs 4 --out results/stand
& $p scripts/review_verify.py
```

[수정 전 반례](../logs/v110/before.txt) 7개가 모두 실패했다. 수정 후 [관련 기존 시험](../logs/v110/follow.txt) 76개와 추가 시험 36개가 통과했다. 관련 시험 명령은 `& $p -m pytest -n 3 tests/fsm/test_follow.py tests/fsm/test_fist.py tests/fsm/test_lean_warning.py tests/unit/test_day13.py -q`다. 기존 907개와 추가 시험은 별도로 실행했다. 새 복사본의 전체 pytest에는 둘 다 포함된다. [review_verify](../scripts/review_verify.py)는 ZIP CRC, 시드 집합, 요구별 점수표와 합격 열의 일치, 새 시험 정지 시각과 재개 여부를 독립적으로 읽는다.

## fd7f111 검토 시점의 재시험

Windows 전용 환경의 [373개 파일](../logs/v110/finalfd7f111/manifest)을 Git 커밋 `fd7f111e2f57d34287c26aa38b4fdeab30f3f0ab`과 대조한 뒤 기존 시험과 두 대본을 실행했다. 이 검토를 마칠 때까지는 문서와 결과물만 수정했다. 이후 후퇴 목표 전달 코드를 수정한 뒤의 재시험은 [D21](D21_closeout.md#최종-코드와-이전-판-대조)에 기록했다. [실행 명령과 자식 종료 코드](../logs/v110/finalfd7f111/execution.json)에서 기존 시험, 기본 대본, 앉기 출발 모두 0이다. 아래 명령에서 새 출력 폴더를 지정하면 재현할 수 있다. 실제 실행은 자식마다 전용 임시 폴더를 두고 병행했다.

[이전 판본 3446528과 비교](../logs/v110/finalfd7f111/comparison.json)한 결과 907개 시험 이름과 판정이 일치했다. 실패·오류·건너뜀은 모두 0건이다. 두 결과 CSV는 바이트 단위로 같았다. 빠진 시드와 120개 ZIP 내부 파일 차이, CRC 오류도 0건이다. ZIP 자체의 생성 시각은 비교에서 제외했다. [감사](../logs/v110/finalfd7f111/audit.json)도 종료 코드 0이었다. 감사의 인식·동작 자료는 기존 기록을 다시 읽었고 [통합 시험 70건](../logs/v110/retry/all.txt)은 같은 코드에서 별도로 실행했던 결과다.

원자료는 Windows 프로젝트의 `results/finalfd7f111`에 남겼다. 로컬 작업 트리의 `results/finalfd7f111/raw.zip`에는 120개 ZIP, CSV, 원시 출력, JUnit XML, 종료 코드와 비교 결과가 있다. Git에서 제외한 이 파일의 SHA-256은 `9957eb710f1bf91f96c7d5138f46ff73b5e0a28279a890ca9831774bf092d99d`다.

## 이전 판본 3446528과 재현 명령

[실제 명령과 종료 코드](../logs/v110/final3446528/execution.json)에는 자식 프로세스별 인수와 실행 시간을 기록했다. 기존 907개만 분리하려고 당시 추가 통합 시험 파일 3개를 제외했다. 아래 명령은 이후 추가한 D20 파일·깊이 경고 시험도 제외한다. 전용 가상 환경에서 위의 환경 변수를 설정하고 새 경로로 재현한다. 같은 이름의 폴더가 있으면 다시 실행하지 않는다.

```powershell
$out = "results/finalfd7f111-replay"
if (Test-Path $out) { throw "Results already exist" }
New-Item -ItemType Directory $out -ErrorAction Stop | Out-Null
& $p -m pytest -n 6 -q --durations=10 --ignore=tests/integration/test_depth_veto.py --ignore=tests/integration/test_file_path.py --ignore=tests/integration/test_retest.py --ignore=tests/integration/test_v110.py --ignore=tests/integration/test_v110_replay.py --junitxml=$out/pytest.xml
$testsExit = $LASTEXITCODE
& $p scripts/eval30.py --day13 --jobs 3 --out $out/basic
$basicExit = $LASTEXITCODE
& $p scripts/eval30.py --day13 --jobs 3 --out $out/stand --sit-stand
$standExit = $LASTEXITCODE
if ($testsExit -or $basicExit -or $standExit) { throw "Exit codes $testsExit $basicExit $standExit" }
```

실제 실행은 임시 폴더를 분리해 병행했다. 위 명령은 같은 인수로 순서대로 실행한다. 세 자식과 별도 감사가 모두 종료 코드 0이었다. [이전 실행과 비교](../logs/v110/final3446528/comparison.json)에서 두 CSV의 차이 0건, 120개 ZIP 내부 파일 차이 0건, CRC 오류 0건이다. ZIP 자체의 생성 시각은 비교에서 제외했다. 비교 파일은 호스트 이름을 제거했다. [최종 감사](../logs/v110/final3446528/audit.json)는 기존 점수와 별도 인식 시험을 대조했으며 급진입 충돌 여부는 여전히 미판정이다.

원본은 Windows 전용 폴더의 `results/final3446528`에 보존했다. 로컬 작업 트리의 `results/final3446528/raw.zip`에는 120개 ZIP과 원시 출력, JUnit XML, 비교 기록이 있다. Git에서 제외한 이 파일의 SHA-256은 `f0869d18db5ad5beac6cb8ed70875bffb14f1a013f6ffe6ca2f3bff989b0bf48`이다.

## 입력 파일 계약

후속 [D20 파일 재생과 정지 궤적](D20_file_replay.md)에서 서기 등록 프레임과 별도 깊이 경고 파일을 추가했다. 아래 표는 fd7f111의 결과다. 파일 재생과 후퇴 재승인 시험의 관찰 범위는 D20에 구분했다.

[review_replay](../scripts/review_replay.py)는 파일과 같은 순서의 10 Hz 관측마다 000000.npz부터 번호를 매긴 부속 자료를 읽는다. 한 프레임의 depth는 컬러와 정렬한 H×W 광축 깊이(m), desk는 수직 하향 가상 카메라의 깊이다. rgb_t, depth_t, map_t, receipt는 같은 기준 시계의 초, button과 follow_off는 PC 입력이다. 화면 카메라는 `--source screen`과 촬영 시점의 q(6축 rad), encoder_t가 필요하다. `--tiled`는 두 512픽셀 영상을 붙인 개발용 합성 파일에만 적용한다. `--mode`는 existing, P, PD, PID 중 하나다. 실시간 연결이나 구동 명령 출력은 없다.

## 기존 대본과 새 시험

[기본 대본](../logs/v110/finalfd7f111/basic.csv)은 R-01, 02, 03, 11, 12, 14, 15, 18을, [앉기 출발](../logs/v110/finalfd7f111/stand.csv)은 R-01, 02, 03, 14를 평가한다. 각각 시드 100~129와 키 150~185 cm 격자의 200~229를 썼다. 최종 자세와 10 Hz 간격은 구분해서 읽는다.

| Windows 실행 | 결과 | 함께 확인한 값 |
|---|---:|---|
| [기존 회귀](../logs/v110/finalfd7f111/pytest.txt) | 907/907 | 2,341.58초, 6개 작업자. [이전 기록](../logs/v110/final3446528/pytest.txt) 907/907 |
| [추가 통합](../logs/v110/retry/all.txt) | 70/70 | 75.40초, 4개 작업자. 별도 실행 |
| 기본 60판 | 60/60 | 서기 최장 4.4초, 50 mm 고정 51/60, 내림 없음 0/60 |
| 앉기 출발 60판 | 60/60 | 서기 최장 5.6초, 50 mm 고정 51/60, 내림 없음 0/60 |

[대조 결과](../logs/v110/finalfd7f111/audit.json)에서 두 묶음 모두 10 Hz 사람과 물건 간격 표본을 합친 통과 수도 60판이다. 두 묶음은 인식기를 거치지 않은 기존 회귀다. 실시간 충돌 안전 전반과 실제 사람 대상 인식 성능은 채점하지 않는다.

## 새 경로의 측정값

| 입력 | 모의 결과 |
|---|---|
| 정상 모의 관측과 깊이 | 0.702초에 이동했다. 3.754초 뒤 1초간 유지되는 범위에 처음 들어갔다. 쉬기 출발이라 기한 판정에서 제외한다. |
| 정지한 눈의 모의 화면 | 좌우 오차 0.00 mm, 높이 +8.50 mm, 600 mm 기준 거리 −4.54 mm. 마지막 1초 축별 최대 범위는 0.001 mm 미만이다. |
| 모의 주먹 | 1.460초 시작, 1.500초 검출과 정지 명령, 1.840초 정지. 추가 이동 6.54 mm. |
| 단축키, 급진입 물체, 과거 깊이, 빈 지도 | 각 1건. 1.500초 명령, 1.840초 정지. 명령 후 5.37 mm 더 이동했다. 3.5초까지 재개 0건이다. |
| 사진 합성 영상 한 동작 | 1.142초 이동, 1.540초 정지 명령, 1.808초 정지. [D15](D15_review.md) 참조. |

시각은 2 ms 적분이 끝난 상태에 해당 걸음의 끝 시각을 붙였다. 앞선 기록은 시작 시각을 붙여 정지 시각이 2 ms 빨랐다. 합성 영상의 10 ms 표본 이동량도 새 시각으로 다시 합산했다. [D17](D17_review.md)에 별도 깊이 선입력과 동시 입력의 구간별 비교를 적었다. 감사 스크립트 실행 성공은 기록 일치를 뜻한다. 전체 간격 충족 여부는 [audit.json](../logs/v110/audit.json)의 all_margins_verified가 false다.

가림과 신호 단절 후 손바닥을 계속 드는 시험 외에, 주먹 뒤 정지 확인과 중립 신호, 새 손바닥이 차례로 들어오면 재승인되는 경우도 검증했다. 통합 시험과 합성 영상은 기존 60판의 점수에 더하지 않는다.

### 27 cm 사례와 2초 후퇴

키 155 cm, 시드 0의 기대기에서 25초에 바로 앉는 대본이다. [review.json](../logs/v110/review.json)의 recline은 각 구간의 10 Hz 최솟값이다.

| 구간 s | 24.9~25 | 25~26.5 | 26.5~27.5 | 27.5~32 | 32~38 |
|---|---:|---:|---:|---:|---:|
| 눈과 화면 중심 거리 m | 0.6400 | 0.2931 | 0.2707 | 0.2707 | 0.5718 |

별도 150 cm 대본은 23초 손바닥부터 2초간 후퇴했다. 25.0초에 S1 hold로 바뀌었지만 stopped는 0이었다. 25.1초에 1을 처음 관측했다. 이 사이 J2는 10.81149°에서 10.75789°로 더 움직였다. 정지 판정 이후에도 25.7초까지 J2가 0.02577° 더 줄었다. 정지 판정은 전 축 0.5°/s 미만이며 완전한 속도 0과는 다르다. 2초 명령이나 6초 기한, 1초 유지 조건을 바꾸지 않았다.

## 해석 범위

실제 RGB-D 동기 영상, 렌즈 실측, 동작 시작 시각 라벨이 있는 실제 주먹과 컵 영상, 실제 관절과 실시간 지연은 미측정이다. 화면 정렬은 좌우 목표를 강제로 추종하지 않는 기존 옆면 기구학을 사용했다. 중앙에 놓인 사람에서 좌우 오차가 0인 결과를 옆으로 이동한 사용자에게 일반화하지 않는다. 가상 깊이의 급진입 물체와 PID 복귀의 범위 초과는 [D17](D17_review.md), [D18](D18_review.md)에 남겼다.

## 발표 및 결과 화면

검증한 수치가 들어 있는 logs/v110에서 `python scripts/review_page.py`가 로컬 HTML용 data.js를 다시 만든다. 결과 페이지에서 계단 목표와 복귀를 선택해 표와 그래프를 바꿀 수 있다. 발표는 인터넷 연결 없이 같은 폴더의 HTML을 열거나 [인쇄용 PDF](review/supplement.pdf)를 읽는다. Windows의 별도 프로젝트 .render 환경에서 Playwright 1.66.1과 Edge를 사용해 `scripts/review_render.py`로 확인했다. 원본 렌더는 팀 프로젝트의 docs/img/final/final_a_work34.png다.
