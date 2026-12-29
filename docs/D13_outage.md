# 13일차 정전 중 계획 거부와 손목 재입력

[직전 검수](D13_recheck.md) 이후의 변경이다. 시험 커밋 `398abf5`에서 113번 하강 거부 직후의 명령이 `descend`였고 명목 각도 재입력 48건 중 20건이 거부됐다.

## 정전 중 거부

통합 실행기가 현재 명령각에서 하강 계획을 확인한 뒤 상태 기계가 같은 모의 시간 2 ms 주기 안에 최종 출력을 정한다. 거부하면 경고음 요청과 화면 지지 안내를 내고 `hold` 시간을 첫 구간부터 누적한다. 보조전원 감시가 남은 대기 0초를 알리면 즉시, 그렇지 않으면 누적 4초 한도에 단락 제동을 요청한다. 동일한 명령각의 거부는 재계산하지 않는다. 단독 상태 기계에 실행기 검사를 연결하지 않으면 계획 거부를 알 수 없다.

[정전 주입 시험](../tests/integration/test_outage_refusal.py)은 시뮬레이터와 실행기를 같은 각에서 시작하고 외장 전원을 첫 관측부터 끈다. 정지각과 접촉 신호를 구분하기 위해 받침 접촉·단락 응답을 주지 않았다.

| 하강 배열 번호 | 모의 결과 |
|---|---|
| 113 | 출발 사람 간격 48.081 mm로 50 mm 미달. 0.002초 계획 거부, 명령각 유지, 기존 34초에서 4초로 제동 요청 시각 정정 |
| 185 | 0.002초 하강 시작, 25.158초 휴식각 도착, 접촉 미확인으로 29.156초 제동 요청 |

두 경우 모두 안착 완료와 전원 차단을 선언하지 않았다. 실제 안착 판정은 휴식각 도착·정지, 접촉 상승, 단락 명령과 응답 상승의 순서를 요구한다. 113번의 [고정 부하 계산](../logs/day13/outage/hold113.txt)은 모터 10.102 W와 기타 6.65 W에서 4초 최저 전압이 정상 16.526 V, 모듈 하나 단선 16.467 V였다. 34초는 양쪽 모두 실패했다. 계산은 제동 요청 전까지만 다룬다. 113번 자동 복귀는 계속 금지한다. 실제 제동과 전압, 알림 전달, 제동 뒤 움직임과 인명 안전, 구조 및 안착은 미판정이다.

## J5 재입력

J5를 라디안에서 0.001°만큼 바꾸는 연산과 도 단위 소수 셋째 자리에서 다시 라디안으로 변환하는 연산은 48건 중 20건의 저장값이 달랐다. 이 20건은 [별도 표](../config/return_decimal.csv)에 정확한 여섯 각으로 추가했다. 실행 시 반올림이나 근삿값 비교는 없다. 총 등록 수는 48 + 108 + 20 = 176개다. 센서 오차나 임의 자세까지 보장하지 않는다.

[추가 검사](../logs/day13/outage/exact.csv)는 관절각을 라디안 그대로 장면에 넣었다. 경로 시간은 20.45206~27.81357초, 자기 충돌 표본은 0건이었다. 물건 40.00001 mm와 사람 50.00001 mm는 검색 상한이다. 연속 구간의 최솟값은 미판정이다. [전원 계산](../logs/day13/outage/decimal_bank.txt)에서 4초 대기와 모듈 하나 단선을 함께 적용한 최저 전압은 8.570 V였다.

## 재현

```sh
out=$(mktemp -d)
for i in 0 1 2 3
do
    uv run --with python-fcl python scripts/final/check_descent.py --decimal "$i" >> "$out/exact.csv"
done
uv run python scripts/final/check_descent_bank.py --decimal > "$out/decimal_bank.txt"
uv run python scripts/final/check_descent_bank.py --hold113 > "$out/hold113.txt"
uv run python scripts/final/recheck_routes.py "$out" --decimal > "$out/table.csv"
diff config/return_decimal.csv "$out/table.csv"
uv run python scripts/final/review_230.py > "$out/plans.csv"
diff logs/day13/recheck/plans.csv "$out/plans.csv"
uv run pytest -q tests/fsm tests/unit/test_recheck.py tests/unit/test_day13*.py tests/unit/test_return_route.py tests/integration/test_outage_refusal.py tests/integration/test_hold.py tests/integration/test_path_stop.py
```

관련 시험 408개가 통과했다. 기존 하강 출발 230개 판정과 108개 추가 표를 재출력해 직전 결과와 일치함을 확인했다. 승인 100개, 113번과 기존 금지 129개는 거부다. 이번에는 60판 중 시드 100·129·200·229만 `scripts/eval30.py`의 `episode(..., day13=True)`로 다시 실행했다. [저장 ZIP](../logs/day13/review/episodes)과 내부 파일 28개가 바이트 단위로 일치했다.

## 독립 검수 보완

[최종 집계](D13_final.md)에서 독립 재실행 범위는 전체 784개 시험과 60판이다. 위의 408개와 4판은 수정자가 먼저 실행한 범위다.

개발 장비에서 각 출발별로 `plan_descent`를 한 번 예열하고 `time.perf_counter()`로 10회 측정했다. [단독 실행](../logs/day13/outage/independent.txt) 중앙값은 113번 6.72 ms, 185번 7.58 ms였다. [다른 검산과 병행](../logs/day13/outage/concurrent.txt)하면 각각 17.06·19.02 ms였다. 두 파일의 첫 두 행은 최솟값·중앙값·최댓값(ms), 나머지는 등록 수와 J5 비교 건수다. 모의 시각에서 같은 주기로 처리해도 실제 제어기에서 2 ms 이내에 계산하거나 제동을 시작한다는 근거는 없다.

통합 실행은 팝업 문구를 `SHOWN` 목록에 기록한다. 경고음은 명령의 요청 플래그까지만 확인했다. 상태명이 유지되면 `events.jsonl`에는 거부 계획만 남고 이후 제동 요청과 경고 플래그는 별도 사건으로 남지 않는다. 시각은 상태 기계의 반환 명령을 직접 기록해 확인했다.
