# 1.1.0 공개 후보 안내

[21쪽 발표](search-timing/presentation.pdf) · [독립 결과 HTML](search-timing/results.html) · [대본](search-timing/script.txt) · [오프라인 대조](../logs/v110/search/layout-timing.txt)

v1.0.2에서 추가한 파일 기반 연구 경로다. 기존 발표와 기본 모의 대본을 유지했다. 이전 발표는 당시 검토 기록이다. 후퇴 판정은 21쪽 발표의 확정 기준을 따른다. [등록값을 확인하는 두 조건](../src/eye_level_arm/run.py) 외의 새 제어·인식 경로는 [review](../src/eye_level_arm/review/)에 분리했다. 후퇴 2초는 유지 명령까지의 시간이다. [두 재시도](D21_closeout.md)에서 관절은 그보다 94 ms 늦게 정지 기준에 들었고, 이후에도 화면은 약 0.282 mm 이동했다.

## 무엇을 볼 수 있나

| 입력과 계산 | 결과와 한계 |
|---|---|
| [손짓](D15_review.md)과 [자동 탐색](D23_search.md) | 실제 영상에서 자동 방식은 손 내림과 컵 잡기 각 한 건의 오정지를 줄였다. 다른 구도 13개와 별도 구간 9개에서 손을 놓쳤고 타자에서 오정지 신호가 한 동작에 1프레임 생겼다. 이미 시간 초과 후라 추가 제동은 없었다. 첫 주먹 구간의 자동 처리 시간 P95는 706 ms였다. 기본 방식 유지. |
| [두 눈과 화면](D16_review.md) · [공개 영상 진단](D22_rgb.md) | 기존 두 영상 965개 중 얼굴과 어깨 동시 유효 0개. 별도 수어 503/511개. 실제 RGB와 가상 깊이의 혼합 결과는 실측 거리가 아니다. |
| [가상 깊이](D17_review.md) · [파일과 시각](D20_file_replay.md) | 원래 급진입 장면의 최소 간격 하한 0은 접촉 미판정이다. 별도 모의 형상 채점은 표본 사이의 안전을 입증하지 않는다. |
| [관절 제어 비교](D18_review.md) | PID는 한 부하에서 빨리 정착했지만 복귀 중 1,396개 표본이 한도를 벗어났다. 기존 제어기를 유지했다. |

발표의 표와 그래프는 프로젝트에서 계산한 수치로 작성했다. [이전 비교 그래프](review/index.html)도 내려받아 볼 수 있다. 기술 문서와 실행 기록의 짧은 개발판 식별자는 측정 순서를 구별하기 위한 값이다. 공개 Git 이력에서 해당 판본을 가져올 필요가 없다. 기록한 당시의 해시는 공개용 경로 정리와 버전 변경 전 값이다.

## 영상·사진·외부 모델 없이 확인

저장소 루트에서 Python 3.11 이상으로 실행한다. 표준 라이브러리만으로 보존된 수치와 코드 해시를 검사한다. 영상 추론을 다시 수행하지 않는다. 해시는 원본과 같은 LF 줄바꿈을 기준으로 한다.

```sh
python -B scripts/review_rgb_check.py logs/v110/rgb
python -B scripts/check_search_logs.py
```

무거운 시험은 별도 Windows x64 프로젝트 복사본에서 수행한다. 다음 명령은 미디어를 받지 않는다. Python과 패키지가 준비되지 않은 경우 설치에 네트워크가 필요하다. 저장소에 포함된 기구 모델과 모의 입력을 쓴다.

```powershell
$env:UV_PROJECT_ENVIRONMENT="$PWD\.venv"
$env:UV_CACHE_DIR="$PWD\results\uv-cache"
$env:UV_PYTHON_INSTALL_DIR="$PWD\results\py"
$env:TEMP=$env:TMP="$PWD\results\tmp"
$env:MPLCONFIGDIR="$PWD\results\mpl"
$env:PYTHONPATH="$PWD\src"
$env:PYTHONUTF8="1"
New-Item -ItemType Directory -Force $env:TEMP | Out-Null
uv sync --locked --python 3.12.14
if ($LASTEXITCODE) { throw "sync failed" }
$p=".\.venv\Scripts\python.exe"
& $p -m pytest -q
if ($LASTEXITCODE) { throw "pytest failed" }
& $p scripts/eval30.py --day13 --jobs 3 --out results/basic
if ($LASTEXITCODE) { throw "basic failed" }
& $p scripts/eval30.py --day13 --sit-stand --jobs 3 --out results/stand
if ($LASTEXITCODE) { throw "stand failed" }
```

[기존 시험 907건과 두 60판](../logs/v110/closeout/regression/comparison.json), [추가 시험 73건](../logs/v110/closeout/integration.txt)은 개발판의 Windows 기록이다. 위 pytest 명령은 두 시험군을 함께 수집한다. 두 60판은 인식기를 거치지 않는다. 입력 유효시간, 6초 판정, 1초 유지와 후퇴 정책은 바꾸지 않았다.

## 별도로 준비하는 입력

1. [D14의 사진·영상 저작자와 이용 조건, 모델 카드](D14_review.md), [D22의 추가 영상과 이용 조건](D22_rgb.md#입력-출처와-재현)을 확인한다. 각 제공처의 조건을 따른다. 구성 모델의 라이선스만으로 세 Tasks 번들 전체의 재배포 허용 여부를 확인할 수 없었다.
2. Windows 전용 환경에서 위 설치까지 마친 뒤 아래를 실행한다. [기본 잠금](../uv.lock)과 별도로 [영상 시험 환경](../requirements-review.txt)을 설치한다. 이후에는 이 환경의 Python을 직접 사용한다. 새로 동기화하면 추가 패키지가 사라질 수 있다.

```powershell
uv pip install --python $p -r requirements-review.txt
if ($LASTEXITCODE) { throw "review dependencies failed" }
& $p scripts/review_assets.py
if ($LASTEXITCODE) { throw "assets unavailable" }
```

3. [입력 목록과 SHA-256](../scripts/review_assets.py)에 맞춰 results/assets에 파일이 있으면 검증하고 없으면 외부에서 받는다. [D19](D19_review.md)의 일괄 스크립트는 이 설치와 다운로드를 포함하므로 별도의 빈 복사본에서만 쓴다. [D22](D22_rgb.md)의 RGB 진단은 추가로 수어·운동·커피·카페 영상을 받는다. [기록된 해시](../logs/v110/rgb/manifest.json)와 대조한다. [D23](D23_search.md)은 이 중 게임·타자·수어·카페와 손 모델이 필요하다. 원본이 없거나 바뀌면 같은 입력의 재측정으로 간주하지 않는다.
4. [동기 파일 재생](D20_file_replay.md)에는 별도의 촬영 시각·등록·깊이가 필요하다. 일반 RGB만으로 실측 목표를 만들지 않는다. 실시간·실물·개인 카메라 시험은 포함하지 않는다.

새로 추가한 결과는 수치·시험 기록과 모의 궤적이다. 입력 원본, 합성 영상, 얼굴 이미지와 모델 번들, 실행 환경과 전송 파일은 포함하지 않았다. 오류 로그는 실행 경로와 작업용 명령을 제거하고 실패 내용은 남겼다. 출력용 PDF의 글꼴은 문서에 포함된 부분집합이며 별도 글꼴 파일을 제공하지 않는다.
