# 눈높이 자동 모니터암

## 1.1.0 · 파일 인식과 모의 관절 제어

[입력 준비와 원본 없는 시험](docs/RELEASE_110.md) · [변경 기록](CHANGELOG.md#110) · [손 탐색 비교](docs/D23_search.md)

실제 파일에서 손과 눈을 읽고 가상 깊이와 결합하는 연구용 경로다. 기본 대본은 그대로 실행된다. 실시간 동작이나 실물 안전을 검증하지 않았다. PID는 복귀 중 관절 한도를 넘어 기본 제어기를 유지했다.

[독립 HTML](docs/search-timing/results.html) · [발표 PDF](docs/search-timing/presentation.pdf) · [10분 대본](docs/search-timing/script.txt) · [D23 재현과 채택 판단](docs/D23_search.md) · [같은 구간 비교표](logs/v110/search/comparison.csv)

자동 탐색은 컵 잡기와 손 내림 각 한 건에서 불필요한 정지를 줄였지만, 다른 구도의 주먹을 놓치고 손바닥 승인도 막았다. 기존 동작을 유지했다.

## 이전 실제 영상 진단과 네 기능 발표

[독립 HTML](docs/brief/results.html) · [발표 PDF](docs/brief/presentation.pdf) · [10분 대본](docs/brief/script.txt) · [D22 입력과 재현](docs/D22_rgb.md) · [영상별 로그](logs/v110/rgb/)

기존 965개 표본 모두 얼굴이 검출되지 않았다. 별도 정면 수어는 503/511개에서 얼굴과 양 어깨를 함께 검출했다. 컵을 든 영상에서 오정지 신호 1건이 나왔다. 실제 RGB와 가상 깊이를 결합한 모의 결과는 실측 거리와 구분했다. 아래는 이전 발표와 검증 기록이다.

## 1.1.0 후퇴 종료와 급진입 검증

[첨부용 단일 HTML](docs/closeout/results.html) · [발표 PDF 16장](docs/closeout/presentation.pdf) · [대본](docs/closeout/script.txt) · [D21 재현과 원자료](docs/D21_closeout.md)

`3f54517`에서 [후퇴의 마지막 목표 전달](src/eye_level_arm/review/loop.py)을 수정했다. 두 모의 재시도 모두 후퇴 시작 2초에 유지 명령을 받았고, 94 ms 뒤 정지 기준에 들어가 2.006초간 유지했다. 그동안 화면 중심은 0.282 mm 더 움직였다. 원래 급진입 장면의 접촉 여부는 미판정이다. 별도 채점 장면에서는 상자가 나타난 첫 표본부터 화면판과 겹쳤다.

Windows 전용 환경에서 [기존 907건과 두 대본 각 60판](logs/v110/closeout/regression/comparison.json), [통합 73건](logs/v110/closeout/integration.txt)이 통과했다.

## 1.1.0 이전 로컬 검토안

[결과 페이지](docs/review/index.html) · [발표 보강본](docs/review/slides.html) · [대본](docs/review/script.md) · [측정 파일](logs/v110)

Windows에서 `fd7f111`의 [기존 시험 907개와 두 대본 각 60판](logs/v110/finalfd7f111/comparison.json), [별도 통합 시험 70개](logs/v110/retry/all.txt)가 모두 통과했다. [두 후퇴 재시도 반례](docs/D20_file_replay.md)는 재출발 0.6초 뒤까지 관찰해 후퇴 완료와 정지는 확인하지 못했다.

HTML은 내려받은 저장소에서 직접 연다. 발표는 좌우 방향키로 넘긴다. 아래 검토안은 Windows 전용 폴더에서 공개 파일과 MuJoCo를 사용한다. 개인 카메라와 실물 구동기는 사용하지 않는다.

| 순서 | 설명 | 실제 코드 |
|---|---|---|
| [D14](docs/D14_review.md) | 기준 구조, 공개 자료, 개발과 시험 분리 | [다운로드와 해시](scripts/review_assets.py) |
| [D15](docs/D15_review.md) | 손바닥 승인과 주먹 정지 | [손 신호](src/eye_level_arm/review/vision.py), [동작별 평가](scripts/review_actions.py) |
| [D16](docs/D16_review.md) | 렌즈, 촬영 각도와 깊이, 홍채와 고개 | [좌표 변환](src/eye_level_arm/review/vision.py) |
| [D17](docs/D17_review.md) | 가상 깊이와 경로 간격 | [점유 추정](src/eye_level_arm/review/depth.py) |
| [D18](docs/D18_review.md) | 기존 위치 서보와 P, PD, PID | [제어기](src/eye_level_arm/review/servo.py) |
| [D19](docs/D19_review.md) | 시험 명령, 비교표와 한계 | [판단과 명령](src/eye_level_arm/review/loop.py), [재생](scripts/review_replay.py) |
| [D20](docs/D20_file_replay.md) | 파일 서기 등록, 별도 깊이 경고, 정지 궤적 | [재생기](scripts/review_replay.py), [영상 시험](scripts/review_file_trials.py), [궤적 대조](scripts/review_file_check.py) |

[검수 반례와 재시험](tests/integration/test_retest.py)에서 자세 전환과 경고, 정지 후 재승인 시 엔코더와 화면 이동을 확인했다. [동작 비교](logs/v110/actions.json)에서 타자 영상 오정지는 1건에서 0건으로 줄었다. [급진입 비교](docs/D17_review.md)에서 깊이 입력을 앞당겨 추가 이동은 줄었지만 간격 하한이 0이라 충돌 여부는 미판정이다. [검증 기록](logs/v110/audit.json)에서 미측정과 기준 충족을 구분했다.

Windows의 새 프로젝트 전용 복사본에서 PowerShell로 `./scripts/review_windows.ps1`을 실행한다. [D19](docs/D19_review.md)에 기능별 개별 명령이 있다. 기존 발표와 아래 기준 실행은 그대로 보존했다.

## 기준판 v1.0.2 · 2026-12-31 · [변경 이력](CHANGELOG.md#102)

6축 모니터암의 외형 설계, 경로·토크·전원 계산, 제어·안전 논리와 MuJoCo 최소 통합 실행이다. 기준판의 기본 대본에는 실물과 [카메라 인식이 없다](docs/D06-4_drive_sensor_bom_plan.md#사람을-알아보는-방법). 대본으로 눈 위치·손바닥·정지 입력을 넣어 세 자세 이동, PC 정지 입력, PC 연결 끊김을 재생한다. 정전은 별도 통합 시험에도 주입했다. 실행 중 사람과의 거리 감시는 구현하지 않았다.

## 버전별로 보기

| 버전 | 브랜치 또는 태그 | 한 일 | 날짜 |
|---|---|---|---|
| 0.1.0 | [`v0.1.0-first-submission`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.1.0-first-submission) | 첫 제출본. 6축 팔 V3와 1\~6일차 문서 | 11/26\~12/2 |
| 0.2.0 | [`v0.2.0-restart-day1-6`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.2.0-restart-day1-6) | 범위를 줄여 다시 시작. 1\~6일차 문서와 새 팔 모델 | 12/2\~12/3 |
| 0.3.0 | [`v0.3.0-drive-sensors`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.3.0-drive-sensors) | 모터 힘 계산, 부품표, 센서 | 12/7 |
| 0.4.0 | [`v0.4.0-safety-exterior4`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.4.0-safety-exterior4) | 외형 4차, 위험 평가, 뒷벽 조건 삭제, 안전 감시 | 12/15 |
| 0.5.0 | [`v0.5.0-repo-structure`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.5.0-repo-structure) | 10일차 표준 폴더 구조 | 12/17 |
| 0.6.0 | [`v0.6.0-exterior14-docs`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.6.0-exterior14-docs) | 최종 외형에 맞춰 1\~8일차 문서 정리 | 12/22 |
| 0.7.0 | [`v0.7.0-final-design`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.7.0-final-design) | 최종 설계, 정전 때 내려오기, 따라가기 | 12/22\~12/23 |
| 0.8.0 | [`v0.8.0-day1-9-review`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.8.0-day1-9-review) | 1\~9일차 검토, 화면 2.5 kg, 최종 높이 | 12/28\~12/29 |
| 0.9.0 | [`v0.9.0-day11-demo`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v0.9.0-day11-demo) | 그래파이트·실버 색, 주먹 정지, 11일차 데모 | 12/29 |
| 1.0.0 | [`v1.0.0`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v1.0.0) | 현재 모델, 12일차 평가와 13일차 결함 수정 | 12/30 |
| 1.0.1 | [`v1.0.1`](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v1.0.1) | 10분 발표 PDF와 3쪽 사용 영상 추가 | 12/30 |
| 1.0.2 | [v1.0.2](https://github.com/0c9h1j5/eye-level-monitor-arm-final/tree/v1.0.2) | 판정 조건과 과업·동작 표, 코드 위치 안내 추가 | 12/31 |
| 1.1.0 | 이 판 | 파일 기반 손·눈 인식, 가상 깊이와 제어기 비교 | 공개 후보 |

[버전별 변경 기록](CHANGELOG.md) · [13일차 수정과 재시험 결과](docs/D13_final.md)

**옛 버전 보는 법** — 표에서 브랜치나 태그를 열거나, 전체를 받은 뒤(약 907 MB) `git switch --detach v0.9.0`처럼 원하는 태그로 이동한다.
현재 버전만 받으려면 `git clone --single-branch https://github.com/0c9h1j5/eye-level-monitor-arm-final.git`을 쓴다(약 392 MB).

![최종 외형 렌더(최종 높이와 그래파이트·실버 배색)](docs/img/final/portfolio/front_hero_43.png)

*최종 외형 렌더(J2 축 239 mm, 전체 높이 815 mm). 렌더는 STEP을 메시로 바꿔 만든 그림이다. [현재 배색](docs/cmf.md#최종-색)은 브러시드 그래파이트 몸체와 실버 관절, 검정 고정부와 패드다.*

[11일차 통합 기록](docs/D11_integration.md) · [시드 0 무음 영상](docs/demo/demo_0.mp4) · [영상별 기능과 코드](docs/demo/README.md#저장소-영상-안내) · [상태와 거리 그림](docs/demo/timeline_0.png) · [재생법](docs/demo/README.md)

## 12일차 30회 평가

[평가 보고](docs/D12_eval.md) · [결과 그림](docs/img/generated/eval30/results.png) · [결함](docs/D12-1_defects.md) · [30판 결과](logs/eval_v09/results.csv) · [시드별 압축 파일](logs/eval_v09/)

시드 100\~129 중 기존 채점은 25/30, 사람·책상·물건의 표본 간격을 더해도 25/30이다. 5판에서 서기 면 오차가 10°를 넘었다. 간격은 실행 뒤 0.1초마다 단순 형상으로 재어 안전 요구 전체는 미판정이다. 12일차 25/30 재현에는 [당시 코드](docs/D12_eval.md) `43d1e94`가 필요하다.

## 13일차 60회 평가

[L01 검증과 한계](docs/D13_checks.md#l01-서기-목표-선택과-보정-기록)에서 실측 보정 후 같은 목표각으로 다시 출발하던 문제를 고쳤다. 6초를 확인한 범위는 키 150\~185 cm 사용자 중 실제 선 눈이 등록값과 축별 20 mm 이내이고, 실제 눈높이가 185 cm 사용자 눈높이(모델 좌표 1.0171 m) 이하인 모의시험 표본이다. 다만 키 151.6\~151.9 cm에서 실제 선 눈이 등록값보다 앞으로 19 mm, 아래로 12 mm를 함께 넘게 벗어나고 기대기에서 1.8초에 걸쳐 일어서면 6.1초까지 걸릴 수 있다. 184 cm에서 선 눈이 15 mm 높으면 이 범위를 벗어나 6.1초가 걸렸다. [Windows 검증](docs/D13_checks.md#l01-windows-검증과-전환-중-거리)에서 시험 907개와 두 대본 각 60판이 통과했다. [단독으로 돌린 355판](docs/D13_checks.md#서기-계획-단독-비교)의 서기 계획은 최대 19.8 ms였고, 렌더와 겹친 실행에서는 291판이 100 ms를 넘었다.

기본 60판 모두 기대기에서 일어설 때 눈과 화면 중심 거리가 일시적으로 0.50 m 미만이었다. 200번의 0.345180 m가 최저다. [기대기에서 바로 앉은 20판](logs/day13/l-check/recline_sit.csv)에서는 눈 거리가 최저 0.271 m까지 줄었고 사람 간격은 최소 201.5 mm였다. R-01은 맞춤 뒤 끝점을 채점한다. 사람·물건 간격은 따로 측정하며 10 Hz 표본에서 기준 위반은 없었다. 실시간 대응과 실물 충돌은 미판정이다.

이전 [상승 중 접근과 서기 보정](docs/D13_checks.md#k01k03-서기-접근과-진입)을 수정했다. 두 출발 자세에서 같은 규칙으로 서기를 계획하고, 접근하면 멈춰 자세가 1초 안정될 때까지 기다린다. 169.6 cm는 4.6초에 진입했다. 170 cm에서 선 눈이 등록보다 40 mm 높을 때는 7.3초로 기한을 넘겼다. [L01 수정 전 Windows 재검증](docs/D13_checks.md#서기-계획-windows-재검증)에서 `b44d7dd`의 전체 시험 893개가 통과했다. [기본 대본](logs/day13/k-recheck/episodes/results.csv)과 [앉기 출발](logs/day13/k-recheck/sit-stand/results.csv)은 각각 60/60판이 통과했다. 내림을 50 mm로 고정하면 각각 51/60, 0 mm로 고정하면 각각 0/60이다.

[추가 355판](logs/day13/k-recheck/standing/results.csv) 중 337판이 통과했다. 7판은 내림 한도로 거부했고, 등록 높이와 30\~40 mm 차이 나는 11판은 6초를 넘겼다. 서기 계획은 최장 12.7771 ms로 계산 예산 100 ms 안에 들었다. 10 Hz 표본에서 접촉과 간격 위반은 없었지만 접근 예측 경고가 남았다. 실시간 대응과 실물 충돌은 미판정이다.

수정 전 Windows `c0ab0a6`에서 [기본 대본](logs/day13/wrist/episodes/results.csv)과 [앉기 → 서기 대본](logs/day13/wrist/sit-stand/results.csv)은 각각 **60/60판**을 통과했다. 기본 대본은 8개 요구, 앉기 출발은 거리·높이·진입·면 각 4개 요구를 채점했다. 같은 궤적에서 내림을 50 mm로 고정하면 두 대본 모두 51/60, 내림이 없으면 1/60이다.

[수정 전 앉기 출발](logs/day13/direct/sit-stand/results.csv)은 56/60이었다. 손목 회전을 줄인 뒤 기한을 넘겼던 네 판이 4.9\~5.7초에 진입했다. 영향을 받은 여덟 판의 면 오차는 0.5°에서 8°로 늘었다. [손목 수정 당시 두 대본의 결과와 한계](docs/D13_checks.md#j01-손목-이동-수정-후-windows-검증)에 최소 간격과 예측 경고를 함께 기록했다. 10 Hz 표본 접촉은 0건이며 충돌과 실시간 대응은 미판정이다.

시드 100\~129와 키 150\~185 cm의 시드 200\~229를 사용한다. 기본 대본은 `uv run python scripts/eval30.py --day13 --jobs 4 --out results/basic`, 별도 25초 대본은 `uv run python scripts/eval30.py --day13 --sit-stand --jobs 4 --out results/stand`로 새 폴더에 기록한다. 기본 대본의 R-18은 단절 후 정지와 쉬기 도착까지만 확인했다. 재연결 뒤 새 손바닥 전까지의 정지는 미판정이다.

## 대본으로 돌려 본 것

`python -m eye_level_arm.run` 한 장면. 입력은 시뮬레이션 값이고, 간격 위반·엔코더 고장·자기 점검은 이 대본에서 쓰지 않는다.

- 손바닥 승인 → 앉기, 따라가기로 기대기·일어서기·다시 앉기(상태 기계는 2 ms마다, 사람 상태는 10 Hz).
- 이동·하강은 같은 계획 함수로 관절 연동·여섯 축 규칙·150 ms 정지 토크를 검사한 시간대로 실행한다. 다시 계획할 때는 명령을 감속하고 관절이 실제로 멈춘 것(0.5 °/s 미만)을 본 뒤 출발한다. 맞춤을 마친 뒤 연결이 끊겨도 하강 계획을 세워 쉬는 자세로 간다.
- 이동 중 PC 정지 입력과 이동 중 PC 연결 끊김을 따로 넣어 따로 채점한다.

## 기본 대본 밖에서 확인한 것

[정전 통합 시험](tests/integration/test_outage_refusal.py)에서 113번 거부와 185번 하강을 확인했다. 실시간 사람 간격 감시는 미연결이다. [등록한 세 표](docs/D13_outage.md)에 정확히 일치하는 출발각은 176개다. 기본 순서는 손목을 먼저 정렬한다. 검산한 출발각에 따라 손목과 J4를 함께 풀거나 J2 18°부터 J3와 함께 접근한다. 185번은 J2를 먼저 10°로 물린다.

- [주먹 고정 시험](tests/fsm/test_fist.py)에서 화면을 그 자리에 고정하고 새 손바닥으로 따라가기를 재개하는지, PC 정지 단축키가 고정보다 우선하는지 확인한다.
- 거리 센서 값 없음·오래된 값·고장 → 정지, 정전 하강·막힘 대기 4 s·단락 제동·안착 신호 순서, 엔코더 이상, 정지 입력 장치 상태, 고개 내밂 알림.
- 상태 기계 불변 조건: 시드를 고정한 무작위 관측 순서 3,000개(2 ms·100 ms, 신호 깜빡임·누락·NaN·정전·정지 입력·끊김 겹침)에서 차단 순서, 정전 대기 4.0 s, 이동 시작 조건, 정지 해제 조건, 예외 없음을 확인한다.
- 이전 G-H1 정전 복귀 230경로의 시간 배분과 보조전원 단자전압 검산.

## 아직 없는 것

아래 목록은 v1.0.2 기본 대본 기준이다. 1.1.0의 별도 파일 입력 경로와 한계는 [시험 안내](docs/RELEASE_110.md)를 참고한다.

- 카메라 인식(사람 상태는 대본 값), 받침 카메라로 쉬는 자세에서 기동.
- 실행 중 사람·물건과의 간격 계산(`clearances`)과 근접 구역 감속, 최종 메시 장면에서의 실시간 제어. 정지 자세와 계획 경로는 최종 장면에서 계산했고, 최소 장면에서 제어한 동작을 최종 장면에서 재생했다.
- 별도 실시간 사람 간격 판정 함수. 등록표와 표 밖 J1 회전의 고정 장면 검사는 적용한다. 기록의 “정전 복귀 확인 생략”은 별도 함수가 없다는 뜻이다.
- 독립 워치독 루프, 충돌 감지 수단, 실물(토크·전류·전원·정지 거리·체결력은 모두 계산).
- 알려진 한계: 전원을 켤 때부터 받침에 놓인 채 정전되면 받침 접촉 상승을 본 적이 없어 구동 전원을 끄지 않는다.
- 알려진 한계: 대기 예산으로 단락 제동에 들어간 뒤에는 쉬는 자세에 닿아도 구동 전원을 끄지 않는다.
- 알려진 한계: 관측이 0.1 s보다 띄엄띄엄 오면 정전 대기 예산(4.0 s)을 마지막 간격만큼 넘을 수 있다.
- 알려진 한계: 연결 끊김 뒤 하강은 대본 세 가지로만 확인했고, 무작위 순서 시험은 상태 기계만 돌린다.

## 코드가 모여 있는 곳

카메라 인식은 아직 구현하지 않았다. 지금은 대본으로 넣은 눈과 어깨 위치로 자세를 판단한다. [판정 조건](docs/D03_requirements.md#임무와-판정-조건)과 [과업 순서](docs/D06-1_functions.md#임무--과업--동작)에 해당하는 코드는 [src/eye_level_arm/](src/eye_level_arm/)에 있다.

| 하는 일 | 파일 |
|---|---|
| 기동 점검 결과 확인 | [control/install.py](src/eye_level_arm/control/install.py) |
| 자세 변화 판단 | [perception/posture.py](src/eye_level_arm/perception/posture.py) |
| 승인·출발·정지·대기 결정 | [decision/fsm.py](src/eye_level_arm/decision/fsm.py) |
| 화면 목표·관절각 계산과 경로 계획 | [control/target.py](src/eye_level_arm/control/target.py) · [control/ik.py](src/eye_level_arm/control/ik.py) · [control/motion.py](src/eye_level_arm/control/motion.py) |
| 간격 입력·연결·전원·관절 범위 검사 | [safety/safety.py](src/eye_level_arm/safety/safety.py) |
| 성공·실패·안전 중단 판정 | [logging/judge.py](src/eye_level_arm/logging/judge.py) |
| 대본 실행과 기울기 등 항목별 채점 | [run.py](src/eye_level_arm/run.py) |
| 거리·시간·간격 등 기준값 설정 | 저장소 루트의 [config/arm.toml](config/arm.toml) |

## 실행

> **기본 실행은 Git이 추적하는 `logs/results.csv`에 한 행을 추가하고 해당 시드 상태표를 덮어쓴다.** 아래처럼 두 출력 경로를 함께 지정한다. `-dirty`는 실행 시작 때 src·config·models·scenes·pyproject.toml·uv.lock만 검사한다. 표시가 없어도 실행 중 변경과 설치 환경은 확인할 수 없다.

```sh
uv sync
uv run python -m eye_level_arm.run --seed 0 --out results/new --logs results/new
```

## 시드 0 결과

**`passed=1`은 `scope=demo_only`에서 채점한 항목만 통과했다는 뜻이다.** [결과표](logs/day13/direct/demo/results.csv)의 `unjudged`에 미판정 요구가 남는다. 충돌 수는 공란이며 전체 안전 적합 여부를 판단할 수 없다.

현행 시드 0은 서기 거리 542.1 mm, 기준선 오차 −2.21 mm, 면 오차 0.5°, 단절 후 쉬기 도착 18.2초, 최대 토크 비율 0.721이다. [11일차 실행 기록](docs/demo/README.md#통합-시험과-판정-범위)의 실패 시드와 구분한다.

| 확인 | 값 | 판정 |
|---|---|---|
| 앉기·기대기·서기 기준 최초 진입(앉기는 첫 손바닥 승인, 기대기는 1 s 유지 뒤 첫 계획 요청, 서기는 일어서기 시작부터, 1 s 유지) | 3.8 · 3.9 · 3.5 s | 쉬기 출발은 참고, 기대기·서기는 6.0 s 이내 |
| 이동 중 PC 정지 입력부터 정지(R-11) | 0.420 s | 합격(1 s 안) |
| 이동 중 PC 연결 끊김부터 정지(R-18) | 0.8 s | 합격(1 s 안) |
| 간격·고개 내밂·숙임·정전·충돌(R-06·08·10·13·19·22) | — | 미판정(이 대본에서 다루지 않음) |
| 기준판 회귀 시험 | [1.1.0 시험 구분](docs/RELEASE_110.md) | [Windows 11 검증](docs/D13_checks.md#l01-windows-검증과-전환-중-거리) 907개 통과 |

## 핵심 수치

| 항목 | 값 | 상태 |
|---|---|---|
| 눈–화면 거리 | 0.50\~0.70 m | 요구 |
| 화면 중심의 기준선 오차 | ±30 mm. 앉기는 눈높이, 기대기는 시선, 서기는 눈 아래 기본 50 mm(앉기·기대기 출발 높이 여유 최대 10 mm 포함, 총 내림 최대 150 mm) | [R-02](docs/D03_requirements.md) |
| 화면 | 2.5 kg 이하 일체형 | 요구 |
| J3 운전 범위 | −85°\~+56.6°(기구 −164.2°\~+58.5°) | 확정 |
| J2 5 s 이동 토크 여유 | 22.7 %(전류 한도 대비) | 계산 |
| 정지 감속 | 150 ms | 사양 |
| 정전 복귀 기한 | 하강 시작부터 30초. 정전 중 버티는 시간은 합계 4초까지 | 설계 |
| 전체 높이 | 815 mm | 확정 |

## 남은 위험

| 위험 | 판정 |
|---|---|
| 정전 복귀 중 사람과의 거리 | [이전 경로 비교](docs/D06-4_drive_sensor_bom_plan.md#정전-복귀와-사람-거리)는 최종 외형과 변경 전 사람 모형을 썼다. 평소 자세 67개의 최소 거리는 51.1 mm였다. |
| 현재 하강 확인 범위 | [13일차](docs/D13_final.md)에 과거 230개 출발 중 100개를 승인했다. 세로 화면 4개를 더한 104개의 전원을 계산했다. 실물 안착은 미확인이다. |
| 화면 아래 두 센서 사이 근거리 빈틈(50 mm에서 약 248 mm) | 남은 위험 |
| 따라가기의 잘못 알아챔·옆 사람·아이·반려동물 | 위험 늘어남, 인식 미구현 |
| 걸쇠 축력(같은 5.55 N·m에 1,233\~3,030 N) | 상판별 시험 전 |
| 정전 중 막혀 4 s를 넘으면 지지 수단 없음(단락 제동으로 천천히 내려앉음) | 남은 위험 |
| 실제 정지 전류·발열·하중 | 실물 시험 전 |

자세한 목록은 [최종 사양 9절](docs/final_spec.md#9-남은-위험과-확인-항목)과 [D08 위험성 평가](docs/D08_risk.md)에 있다.

## 더 보기

[10분 발표 PDF](발표자료/monitor-arm-presentation-10min.pdf) · [3쪽 사용 영상](발표자료/monitor-arm-usage.mp4) · [영상 설명과 1\~9일차 흑백 판](발표자료/README.md) · [문서 지도와 일차별 문서](docs/README.md) · [최종 사양 기준표](docs/final_spec.md) · [모델](models/final/README.md) · [설정](config/arm.toml) · [구조 대응표](docs/D10_structure.md) · [작업 규칙](CONTRIBUTING.md)

시험은 판단·안전 논리의 회귀 시험이며 제품 검증이 아니다.
