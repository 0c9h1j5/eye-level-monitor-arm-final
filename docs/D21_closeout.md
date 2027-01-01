# D21. 후퇴 종료와 급진입 간격 검증

[첨부용 HTML](closeout/results.html) · [발표 PDF](closeout/presentation.pdf) · [대본](closeout/script.txt) · [모의 궤적과 결과](../logs/v110/closeout/) · [이전 판 D20](D20_file_replay.md)

## 변경 범위

기준은 `18bd05b`다. 런타임 수정은 `3f54517`의 [Replay.tick](../src/eye_level_arm/review/loop.py) 한 곳이다. [이전 결과 페이지](review/index.html), [이전 12장 PDF](review/supplement.pdf), 기존 v14와 1.0.2 정책은 보존했다. 별도 승인이나 새 목표를 만들어 내는 경로를 추가하지 않았다.

### 어떤 입력을 썼나

| 영역 | 이번 자료의 입력과 근거 | 해석 범위 |
|---|---|---|
| 손짓 | [공개 자료와 분리 기준](D14_review.md), [회귀 사진 3장·타자 영상 1편과 독립 사진 2장](../logs/v110/actions.json), [공개 사진 합성 1건](../logs/v110/composite.json) | 컵 손 미검출. 실제 연속 주먹 영상의 정지율 미측정. 후퇴 재시도에는 모의 손 특징 사용 |
| 눈 정렬 | [0.78 m 가정 깊이, 2픽셀 홍채 이동 30표본](D16_review.md), 공개 영상 2편 | 모의 표준편차 8.67 → 1.16 mm. 실제 얼굴·양 어깨 동시 유효 0/965 |
| 깊이 | [MuJoCo 하향 깊이](../src/eye_level_arm/review/depth.py), [계획과 모의 관절](../scripts/review_trials.py), 별도 채점 장면 | 센서의 간격 하한과 화면판·상자의 기하학적 겹침을 분리 |
| 관절 | [같은 부하와 계단 목표를 사용한 모의 서보](../src/eye_level_arm/review/servo.py), 아래의 2 ms 궤적 | 6축 위치·속도와 화면 중심을 확인. 실시간·실물·전체 인체 간격 미측정 |

실제 동기 RGB-D와 모델 번들 전체의 재배포 조건은 확인되지 않았다. 첨부 파일에는 원본 사진·영상·모델을 넣지 않았다. 기존 손짓·눈·서보 비교 자료는 이전 측정을 인용했다.

## 후퇴 재시도

[검증 스크립트](../scripts/review_closeout.py)의 `fixture`는 [기존 시험 함수](../tests/integration/test_depth_veto.py)를 별도 모듈에서 그대로 호출한다. 기록용 `Recorded.tick`은 제어 주기마다 적분 전 MuJoCo 시각·각도·속도·화면 중심을 읽고, 본래의 `Replay.tick`을 한 번 실행한 뒤 같은 시각에 발행한 명령을 저장한다. FSM·계획·제동 메서드나 시뮬레이터 상태를 대신하지 않는다. 목표 열은 후퇴 계획의 최종 목표를 사후 대조용으로 전체 행에 표시한다.

- 두 경우 모두 기대기 도착 상태에서 시작한다. 0.698초에 별도 지도를 받고 0.700초 후퇴를 차단한다. 2.000초 새 손바닥으로 정지를 해제한다.
- `blocked`는 3.100초까지 상자가 남아 경로가 막힌다. `stale`은 이때 2.900초에 촬영한 빈 경로 지도를 받는다. 지연·역순·영상 비동기가 겹치며 지연만의 영향은 분리하지 않았다.
- 3.200초부터 정상 지도를 받고 4.300초에 정지를 해제한 뒤 5.400초에 다시 승인한다. 6.000초까진 입력이 기존 시험과 동일하다. [이전 원자료](../logs/v110/retry/final.txt)의 6.000초 각도·화면 중심·최대 절대 각속도를 대조했다. 두 경우 모두 S10, J2 18.85928°, 화면 Y −486.174 mm, 최대 6.38649°/s였다.
- 이후 9.500초까지 관찰한다. 10 Hz·40 ms 지연, 동일한 눈·어깨 특징과 0.87 m 깊이, 장애물 없는 책상 지도와 같은 손바닥(0.95, 펼친 손가락 4개)을 유지한다. 중립 동작, 새 승인, 버튼, 추가 경고를 넣지 않는다.

### 마지막 명령과 실제 수렴

기존 연동 코드는 S10에서 S1로 바뀔 때 `Executor.stop`이 경로를 지운 뒤 마지막 명령을 요청했다. 그 결과 직전 목표가 남았다. 7.400초의 명령과 계획 목표 차이는 최대 0.0000256°였다. 이 차이는 당시 도착 허용치보다 작았지만 계획의 마지막 명령을 빠뜨린 연동 결함이었다.

수정 후에는 정상 종료이고 경로 종료 시각에 도달했을 때만 `Executor.command`로 마지막 목표를 확정한다. 시각 뺄셈의 부동소수점 오차를 보정하기 위해 다음 표현 가능 수를 쓰고 실행기가 승인한 경로 시간으로 제한한다. 제어 주기나 관측 시각을 앞당기지 않는다. 같은 주기의 정지키와 빈 깊이 경고는 이 처리를 건너뛴다. 정상·버튼·빈 경고는 별도 회귀로 확인했다.

검증 조건은 모든 축 목표 오차 0.5° 미만과 절대 속도 0.5°/s 미만이다. 종료 뒤 처음 속도 조건을 만족한 시점부터 관찰 끝까지 두 조건이 1초 이상 이어지는지, 새 구동·계획·속도 기준 재초과 없이 명령이 일정한지 확인했다. 마지막 화면 중심과 목표의 3차원 오차 1 mm 미만도 검증했다. 이 추가 관찰 기준을 제품 정책으로 적용하지 않았다.

두 재시도는 서로 다른 차단 원인이지만 후퇴를 시작한 뒤 관절과 화면의 궤적은 같다. 같은 모의 입력을 재생한 두 결과를 독립적인 사용자 표본으로 환산하지 않는다.

| 시각 (초) | 상태와 명령 | J2 (°) | 화면 Y (mm) | 최대 절대 각속도 (°/s) | 최대 목표 오차 (°) |
|---|---|---:|---:|---:|---:|
| 5.400 | S10 후퇴 시작 | 20.00000 | −494.502 | < 0.001 | 12.800 |
| 6.000 | S10 후퇴 중 | 18.85928 | −486.174 | 6.386 | 11.140 |
| 7.400 | S1 유지 명령 | 11.28582 | −427.454 | 1.296 | 0.126 |
| 7.494 | S1 정지 기준 첫 충족 | 11.23266 | −427.022 | 0.497 | 0.048 |
| 9.500 | S1 관찰 종료 | 11.20000 | −426.760 | < 0.001 | < 0.001 |

| 축 | 계획 목표 (°) | 9.500초 실제 (°) | 후퇴 시작 이후 최대 절대 속도 (°/s) | 7.400초 속도 (°/s) | 7.494초 속도 (°/s) |
|---|---:|---:|---:|---:|---:|
| J1 | 0 | 0 | < 0.001 | 0 | 0 |
| J2 | 11.2 | 11.2 | 8.207 | −0.890 | −0.339 |
| J3 | −11.7 | −11.7 | 11.928 | 1.296 | 0.497 |
| J4 | 42.9 | 42.9 | 5.986 | 0.655 | 0.238 |
| J5 | 0 | 0 | < 0.001 | 0 | 0 |
| J6 | 0 | 0 | < 0.001 | 0 | 0 |

숫자는 반올림했다. 화면 중심 Y의 목표 변화와 실제 변화는 각각 +67.742519 mm였다. [수정 전](../logs/v110/closeout/before.json)과 [수정 후](../logs/v110/closeout/retries.json) 모두 7.494초에 정지 기준을 처음 충족했다. 수정 전후 이때부터 관찰 끝까지 화면 중심의 누적 이동은 각각 0.281527 mm, 0.281587 mm다. 명령 오차 수정으로 제동 시간이 줄거나 잔여 움직임이 사라진 것은 아니다. 두 경우 모두 수정 후 7.400초부터 명령 변화폭은 0°였고, 7.494~9.500초 동안 속도 기준 재초과나 다시 시작한 경로가 없었다. 정지 기준에 들어간 뒤 J2는 −0.032661° 변했다. 마지막 1초 최대 속도는 약 0.0000174°/s였다. 목표를 유지해 위치 서보가 수렴하는 동안 움직임이 남았다.

**후퇴 판정 기준**은 2초에 유지 명령을 내리고 관절 정지 기준 진입 시각을 따로 기록하는 것이다. 두 모의 사례에서 2.094초에 정지 기준에 들어갔다. 실물 정지 보장은 아니다. 정책과 속도·도착 임계값, 6초 판정·1초 유지 조건은 바꾸지 않았다.

별도 구분할 값도 있다. 0.800초에 장애물이 없어졌던 [단일 사례 재실행](../logs/v110/closeout/selected.txt)은 3.100초에 출발하고 5.100초에 유지 명령을 받았다. 5.194~6초 J2 변화는 −0.032653°다. [D20 이전 판](D20_file_replay.md)의 −0.032646°는 수정 전 결과다. 기존 150 cm 대본의 25.1~25.7초 변화 −0.02577°는 별도 10 Hz 기록이다.

## 급진입 장면과 채점 근거

[기존 장면](../scripts/review_trials.py)의 `render`는 책상과 물체만 있는 깊이 영상 두 종류를 만든다. 제어기는 수신 주기에 따라 추정 지도를 교체한다. 물체가 도중에 연속적으로 걸어 들어오는 궤적은 저장하지 않는다. [ArmSim](../src/eye_level_arm/io/sim.py)은 같은 월드에서 물체와 접촉하는 모델이 아니며 화면판의 접촉 반응도 꺼져 있다. 따라서 센서 간격 하한이 0인 원래 네 실행의 충돌 여부는 계속 미판정이다.

별도 대조에서는 원래 상자 크기와 위치 및 진입 시각을 유지하고, 상자가 순간적으로 나타나 2.400초 직전까지 고정된다고 명시했다. 깊이 입력 수신 일정은 기존과 같다. 특히 주 지도 교체 시각과 물체의 출현·제거 시각을 동일하게 강제하지 않았다. A는 회귀, B는 위치와 시각을 바꾼 독립 조건이다. 각각 주 관측만 받는 경우와 별도 경고를 먼저 받는 경우를 비교했다.

| 장면 | 출현 시각 | 중심 (m) | 반치수 (m) |
|---|---:|---|---|
| A | 1.460초 | (0, −0.19, 0.22) | (0.07, 0.07, 0.215) |
| B | 1.710초 | (0, −0.31, 0.22) | (0.07, 0.07, 0.215) |

1. 입력 생성 단계만 상자 좌표를 쓴다. `trial`은 렌더링한 깊이에서 추정한 지도로 실행한다. 이전 [측정 파일](../logs/v110/review.json)의 출현·명령·정지 시각, 명령 전·후 이동량과 간격 하한을 대조한다.
2. 제어가 끝난 후 별도 채점용 `ArmSim`에 기록된 관절각을 입력해 `mj_forward`로 화면판의 실제 상자 중심과 회전을 구한다. 반치수는 (0.306, 0.0095, 0.182) m이다. 센서 점유 상자와 외형을 둘러싼 여섯 상자는 이 계산에 쓰지 않는다.
3. 채점 전용 두 상자의 부호 있는 거리 `mj_geomDistance`와 분리축 검사를 비교한다. 두 상자의 면 법선 여섯 개와 축 쌍의 외적 중 길이가 0에 가까운 축을 제외해 검사한다. 단위축 u에 투영한 중심 거리에서 양쪽 투영 반폭을 뺀 값의 최댓값이 −0.00001 mm 미만이면 겹침, 절댓값이 0.00001 mm 이하면 경계로 분류한다. 최소 간격은 부호 있는 거리를 0 이상으로 제한한다. 검사 전 20 mm 분리, 맞닿음, 5 mm 겹침, 90° 회전 후 12 mm 분리 네 기준 장면을 확인한다.
4. 2 ms마다 관측하고 명령 시각 표본은 명령 전·제동 두 구간에 모두 포함한다. 전체 열은 출현부터 2.398초까지 중복 없이 센다. 표본 사이를 연속 검사하지 않았다. 화면판과 상자의 기하학적 겹침은 실제 충격이나 접촉력을 측정한 결과가 아니다. 팔 전체와 사용자의 충돌, 실물 안전을 판정할 수 없다.

| 조건 | 명령 / 정지 (초) | 감지 전 / 제동 중 화면 이동 (mm) | 전 / 제동 표본 수 | 별도 형상 최소 간격 전 / 제동 (mm) | 상자 존재 중 겹친 표본 |
|---|---|---|---|---|---|
| A 주 지도 | 1.500 / 1.840 | 1.17 / 5.37 | 21 / 171 | 0 / 0 | 470 / 470 |
| A 별도 경고 | 1.480 / 1.818 | 0.58 / 5.22 | 11 / 170 | 0 / 0 | 470 / 470 |
| B 주 지도 | 1.800 / 2.172 | 3.74 / 7.74 | 46 / 187 | 0 / 0 | 345 / 345 |
| B 별도 경고 | 1.740 / 2.108 | 1.21 / 7.26 | 16 / 185 | 0 / 0 | 345 / 345 |

[네 대조 실행](../logs/v110/closeout/intrusions.json) 모두 상자가 나타난 첫 표본부터 화면판과 이미 겹쳤다. 겹침은 0 mm라는 숫자만으로 추정하지 않고 두 기하 검사에서 확인했다. 이 출현 조건에서는 더 이른 정지 명령으로 추가 이동을 줄여도 최초 겹침을 피할 수 없다. 실제 물체가 밖에서 접근하는 속도나 안전한 진입 거리를 입증한 시험은 아니다.

## 재현과 파일 구성

Windows 전용 Python·캐시·프로젝트 경로는 [D19](D19_review.md)를 따른다. 기존 기록이 있는 폴더에 덮어쓰지 말고 전체 저장소의 시험 입력과 `logs/v110/review.json`, `logs/v110/retry/final.txt`가 있는 상태에서 실행한다. 아래 검증 명령은 카메라나 동영상 파일에 접근하지 않는다. Python 최적화 옵션으로 검증용 assert를 제거하지 않는다.

```powershell
$p = ".\.venv\Scripts\python.exe"
$env:PYTHONPATH = "$PWD\src"
$env:TEMP = $env:TMP = "$PWD\tmp"
$env:MPLCONFIGDIR = "$PWD\tmp\mpl"
$env:OPENBLAS_NUM_THREADS = "1"
$env:PYTHONDONTWRITEBYTECODE = "1"
$env:PYTHONUTF8 = "1"
$out = "results/closeout-replay"
& $p scripts/review_closeout.py $out
if ($LASTEXITCODE) { throw "Verification failed" }
& $p scripts/review_evidence.py $out
if ($LASTEXITCODE) { throw "Trace audit failed" }
& $p -m pytest -n 4 -q tests/integration/test_depth_veto.py tests/integration/test_file_path.py tests/integration/test_v110.py tests/integration/test_v110_replay.py tests/integration/test_retest.py --tb=short
```

- [통합 73건](../logs/v110/closeout/integration.txt)과 [종료 코드](../logs/v110/closeout/integration_exit.txt). 기존 70건에 정상 종료·종료 시점 버튼·빈 별도 지도 3건을 추가했다.
- [연장 실행](../logs/v110/closeout/run1.txt)과 [종료 코드](../logs/v110/closeout/run1_exit.txt). [수정 전 실패](../logs/v110/closeout/before.txt)와 같은 시각의 마지막 명령을 검사한다.
- [CSV 6개](../logs/v110/closeout/traces.zip). `blocked`와 `stale`은 0~9.500초의 4,751개 표본에 각도(°), 속도(°/s), 화면 중심(mm), 상태와 명령을 담았다. `object`와 `late`의 주 지도·별도 경고는 진입 상자 존재 시간 동안 관절각(rad), 중심(m), 화면판 회전행렬, 상자 중심(m), 분리축과 부호 있는 거리 및 간격(mm)을 담았다. 파일의 기하 정보는 제어 완료 후 추가했다.
- [CSV 재검사](../scripts/review_evidence.py)는 FSM이나 실행기를 호출하지 않고 저장한 수치로 재출발, 명령, 속도, 목표 오차, 간격과 겹침 표본 수를 다시 센다. [대조 로그](../logs/v110/closeout/trace_audit.txt)와 [그래프용 10 ms 표본](../logs/v110/closeout/chart.json)을 남겼다.

### 기존 시험의 재현

같은 전용 환경에서 한 번도 사용하지 않은 결과 폴더를 선택한다. 이번 실행은 세 자식을 각각 전용 임시 폴더로 실행했고 아래는 순차 재현 예다. 기존 시험에서 제외한 다섯 파일은 위의 통합 73건으로 따로 실행한다.

```powershell
$reg = "results/closeout-regression"
New-Item -ItemType Directory -ErrorAction Stop $reg | Out-Null
$env:OMP_NUM_THREADS = $env:MKL_NUM_THREADS = "1"
& $p -m pytest -n 6 -q --durations=10 --ignore=tests/integration/test_depth_veto.py --ignore=tests/integration/test_file_path.py --ignore=tests/integration/test_retest.py --ignore=tests/integration/test_v110.py --ignore=tests/integration/test_v110_replay.py --junitxml=$reg/pytest.xml
$testCode = $LASTEXITCODE
& $p scripts/eval30.py --day13 --jobs 3 --out "$reg/basic"
$basicCode = $LASTEXITCODE
& $p scripts/eval30.py --day13 --jobs 3 --sit-stand --out "$reg/stand"
$standCode = $LASTEXITCODE
@{pytest=$testCode; basic=$basicCode; stand=$standCode} | ConvertTo-Json | Set-Content "$reg/exit.json"
```

### 첨부 파일을 다시 만들고 확인하는 방법

저장소 루트에서 보존된 [이전 표](review/data.js)와 이번 채점 결과를 사용한다. 첨부용 HTML은 로컬 스크립트, 스타일과 수치가 내부에 있어 파일 하나로 열린다. PDF는 [16장 발표 HTML](closeout/slides.html)을 Windows Edge에서 출력한다. 대본은 UTF-8 BOM이 있는 일반 텍스트다.

이미 전용 `.render`에 Playwright 1.66.1이 설치돼 있고 Windows Edge가 있는 경우 아래처럼 확인할 수 있다. PDF 검사용 패키지는 별도 프로젝트 하위 폴더에만 설치한다.

```powershell
& $p scripts/review_portable.py
if ($LASTEXITCODE) { throw "Build failed" }
$render = ".\.render\Scripts\python.exe"
$env:UV_CACHE_DIR = "$PWD\cache\pdf9"
uv pip install --python $render --target results/pdf9lib pypdfium2==5.16.1 pillow==13.0.0
if ($LASTEXITCODE) { throw "PDF dependencies failed" }
& $render scripts/review_delivery.py results/separate
if ($LASTEXITCODE) { throw "Layout check failed" }
$saved = $env:PYTHONPATH
try {
  $env:PYTHONPATH = "$PWD\results\pdf9lib"
  & $render scripts/review_readback.py results/separate
  if ($LASTEXITCODE) { throw "PDF check failed" }
} finally { $env:PYTHONPATH = $saved }
```

[독립 열기 검사](../scripts/review_delivery.py)는 각각 다른 빈 폴더로 복사하고 오프라인에서 결과 페이지의 폭 1280·390 px, 제어 구간 전환, 표와 그래프, 발표 16장, 대본 항목을 확인한다. [PDF 재검사](../scripts/review_readback.py)는 복사된 PDF를 다시 열어 수치와 페이지 수를 확인하고 두 장의 미리보기 묶음을 만든다. 원본 사진과 영상은 이 과정에 쓰지 않는다.

### 최종 코드와 이전 판 대조

Windows 프로젝트 전용 환경에서 실행 전 [373개 파일](../logs/v110/closeout/regression/manifest)을 `3f54517821ec0398dd69341fcbaf88661353f152`의 Git 객체와 대조했다. 이후 변경은 검증 스크립트·기록과 문서에 한정했다. [자식별 실행 명령과 종료 코드](../logs/v110/closeout/regression/execution.json), [이전 fd7f111과의 대조](../logs/v110/closeout/regression/comparison.json), [판정표](../logs/v110/closeout/regression/audit.json)를 보존했다.

| 구분 | 결과 | 자식 종료 코드 | 이전 판과 대조 |
|---|---:|---:|---|
| [기존 시험](../logs/v110/closeout/regression/pytest.txt) | 907/907 · 2437.15초 | 0 | JUnit 시험명과 결과 일치, 건너뜀 0 |
| [기본](../logs/v110/closeout/regression/basic.csv) | 60/60 | 0 | CSV 일치, 60개 ZIP 내부 파일 차이 0 |
| [앉기 출발](../logs/v110/closeout/regression/stand.csv) | 60/60 | 0 | CSV 일치, 60개 ZIP 내부 파일 차이 0 |
| [통합](../logs/v110/closeout/integration.txt) | 73/73 | 0 | 기존 70건에 회귀 3건 추가 |

두 대본의 서기 진입 최장 시간은 각각 4.4초와 5.6초였다. 6초 판정·1초 유지를 적용했다. 화면 내림을 50 mm로 고정하면 각 51/60, 내림을 없애면 각 0/60인 기존 비교 결과도 같았다. 대본은 인식기를 거치지 않는다. `review_verify.audit`의 대본 항목은 새 기록에서 계산했고 나머지 항목은 이전 `review.json`과 `actions.json`을 재사용했다. 감사 종료 코드는 0이다.

Windows의 `results/finish10`에 자식별 로그와 전체 자료를 보존했다. 로컬 작업 트리의 `results/finish10/raw.zip`은 비추적 원자료 사본이다. SHA-256은 `dc83422a4273467750ebff486b0425915ad025384f14b8c8915837fac2d84df0`이다. 판별 ZIP의 해시와 내부 파일 대조 결과는 위 비교표에 포함했다.

최종 [오프라인 실행 기록과 SHA-256](../logs/v110/closeout/layout.txt), [PDF 16쪽 읽기 기록](../logs/v110/closeout/pdf.txt)을 남겼다. 두 검사 모두 종료 코드 0이다. 전송 후 네 파일의 해시가 복사본과 일치했다. 화면 캡처와 PDF 전체 페이지를 열어 표·그래프·한글 표시를 대조했다.
