# 13일차 두 번째 독립 검수와 반례 수정

[13일차 최종 결과](D13_final.md) · 2026-12-29 · [직전 평가](D13_review.md) · [230개 출발 재검산](../logs/day13/recheck/plans.csv) · [후속 정전 거부와 재입력 검사](D13_outage.md)

**원본 인덱스 113은 이동 목표와 자동 복귀를 거부한다.** 서 있는 사람의 몸통이 출발 순간부터 화면과 48.081 mm밖에 떨어져 있지 않다. 출발을 그대로 두고 어떤 순서로 움직여도 R-10의 50 mm를 경로 전체에서 지킬 수 없다. 이 상태에서 이미 전원이 끊어졌을 때 안전하게 구조하거나 안착시키는 방법은 미판정이다.

## 복귀 계획과 간격

번호는 60판의 시드와 별개인 옛 하강 배열의 0부터 시작하는 인덱스다. 230개를 모두 계획기에 넣었다. 30초는 안착 유지 1초를 포함한다.

| 출발 범위 | 출발 수 | 직전 시간·연동·토크 통과 | 이번 승인 | 거부 사유 |
|---|---:|---:|---:|---|
| 현행 운전 범위 안 | 55 | 55 | 54 | 113번 출발 간격 |
| 종전 범위 안에서 새로 벗어남 | 46 | 46 | 46 | — |
| 종전부터 범위 밖 | 129 | 0 | 0 | J3 양수에서 손목이 0°를 벗어남 |
| 합계 | 230 | 101 | 100 | 130개 거부 |

[기존 순차 복귀 57개와 J5 변동 48개](../logs/day13/recheck/candidates.csv)에서 원본 113·185번의 사람 간격 위반을 재현했다. FCL로 가동부와 사람 세 자세, 물건·책상, 자기 충돌을 검사했다. 구간마다 50 ms 이하이고 관절 증분은 0.5° 이하다. 첫 열은 출발 이름이고 뒤는 시간(s), 물건·사람 간격(mm), 자기 충돌, 정지·정적 토크 비율, 최근접 물건, 연동 통과 순이다. **113·185 이외의 40.00001과 50.00001은 탐색 상한**이다. 해당 문턱까지 위반을 발견하지 않았다는 의미이며 실제 최소 거리로 쓰지 않는다.

| 번호 | 출발 사람 간격 mm | 종전 최솟값 mm | 변경 내용 | 변경 후 |
|---|---:|---:|---|---|
| 113 | 48.081 | 40.756 | 승인 목록에서 제외 | S3 목표·자동 하강 모두 거부 |
| 185 | 144.321 | 45.801 | J1 유지, J2를 15°에서 10°로 먼저 물리고 J4·J5·J6를 함께 정렬 | 사람 68.475 mm, 물건 49.539 mm, 25.155초 |

[출발과 변경 후 측정](../logs/day13/recheck/diagnose.csv)에서 185번은 자기 충돌 표본 0건이다. 앞서 검사한 48개와 이번에 검사한 순차 55개, 새 185번을 합쳐 104개다. 여기에는 원본 100개와 세로 4개가 포함된다. [보조전원 재계산](../logs/day13/recheck/current.txt)은 승인한 104개에서 4초 대기와 모듈 하나 단선을 함께 적용해 104/104, 최저 6.837 V였다. 직전 전원 105/105만으로 경로의 안전을 판정할 수 없었다.

## J5를 0.001° 바꾼 경우

기존 표 48행의 J5를 0 쪽으로 0.001° 옮기고 0°라면 +0.001°를 더했다. [수정 전 재현](../logs/day13/recheck/near_before.csv) 결과 시간 초과 15건, 계획이 나온 33건 중 안착 직전 물건 간격 미달 20건이었다. 운전 범위 안 19건에서는 각각 12건, 5건이었다. 75번 변형은 J2 20°·J3 55.4°에서 머그컵까지 38.669 mm였다. 원래 표와 정확히 일치하지 않으면 손목을 먼저 돌리거나 뒤 접기 조건에서만 병행 경로를 시도해, 시간이 늘고 컵 회피에 필요한 J2 18° 접근도 빠졌다.

각 변형을 독립 출발로 검사했다. 48건 모두 병행 정렬과 해당 출발의 안착 경유점으로 연동·시간·토크·간격·자기 충돌 표본을 통과했다. [추가 전원 검산](../logs/day13/recheck/supplement.txt) 106개에는 이 48건, 원본 순차 55건, 새 185번, [이전 범위 밖 복귀 시험 2건](../logs/day13/recheck/outside.csv)이 포함된다. 위의 104개와 중복되므로 합산하지 않는다. 기존 J5 ±93° 경계 시험도 [경로 2건](../logs/day13/recheck/limits.csv)과 [전원](../logs/day13/recheck/limits_bank.txt)을 별도로 검사했다.

- 손목이 0°를 벗어나면 [기존 표](../config/return_samples.csv) 또는 [추가 표](../config/return_recheck.csv)와 여섯 관절각이 정확히 일치해야 한다. 표 밖 값은 자동 하강과 해당 목표 승인을 거부한다. 반올림하거나 가까운 각도의 결과를 빌리지 않는다. 이 방식은 미확인 경로 실행을 막지만 실제 엔코더 오차가 있을 때 자동 복귀가 막힐 수 있다.
- 손목이 0°이고 J1만 회전한 표 밖 출발도 컵에 가까워질 수 있다. 이 경우 고정 장면의 외접 상자를 사용해 같은 시간·각도 간격으로 사람 세 자세와 물건 간격을 검사한다. 이 검사는 거부용이다. 표 밖 경로의 전원·자기 충돌·실시간 기한을 보장하지 않는다.
- 표를 쓰더라도 연동과 정지 토크, 복귀 시간을 다시 검사한다. 표본 사이, 움직이는 사람, 물건 재배치, 이동 중 정전, 실제 손과 케이블, 실제 안착은 미판정이다. 실시간 사람 감시와 전원·형상 실증은 남아 있다.

## 서기 후보 탐색

기존 방식은 J4 상한과 면 기울기 하한을 동시에 고정해 거리 경계만 찾았다. 기본 후보가 없으면 J2, J2+J3, 화면 기울기를 함께 바꾸고 거리·높이·관절 한도를 만족하는 격자 중 내림이 작은 후보부터 주변을 좁힌다. 전역 최적을 증명한 것은 아니다. 눈의 X는 0이고 수평 시선이다. 출발은 [0,19,−20,34,0,0]°다.

| 눈 Y, Z m | 내림 mm | 거리 mm | 높이 오차 mm | 기울기 ° | 이동 s | 하강 s |
|---|---:|---:|---:|---:|---:|---:|
| −1.050, 0.850 | 50 | 621.494 | −30.000 | 0 | 3.864 | 24.270 |
| −1.100, 0.960 | 123.982432 | 700.000 | −30.000 | −10 | 4.014 | 24.026 |
| −0.650, 0.700 | 50 | 511.771 | +30.000 | 0 | 4.954 | 20.321 |
| −0.730, 1.000 | 127.043108 | 500.000 | −30.000 | −10 | 3.335 | 24.320 |

[반올림 전 값과 경로 표본](../logs/day13/recheck/eyes.txt)에서 이동·복귀 중 자기 충돌 표본은 0건이다. 거리와 높이 한계에 여유가 거의 없다. 사람 간격은 기존 장면 세 자세 기준이고 이 새 눈 좌표에 맞춘 전신 모형, 새 서기 경로의 보조전원과 실제 사용성은 미판정이다.

## 영향 범위

두 번째 검수 당시 사본에서 자동 시험 780개가 통과했다. 추가 출발 표 108개는 경로와 전원 기록을 확인해 재출력한 결과와 일치했다.

[60판 재실행](../logs/day13/recheck/episodes/results.csv) · [집계](../logs/day13/recheck/summary.txt) · 제어 코드 `528eda8`. 기존 100\~129와 키 표본 200\~229가 각각 30/30 통과했다. 옛 눈높이 기준은 각각 0/30과 1/30, 고정 50 mm는 30/30과 21/30이었다. 60판의 [기존 ZIP](../logs/day13/review/episodes)과 이번 결과의 내부 파일 420개가 바이트 단위로 일치해 ZIP은 한 벌만 보관했다. 요약 CSV도 실행 버전 외에는 일치했다. 기존 표본의 접근 예측 경고 34개는 남았다.

첫 회귀 시험에서 새 차단 규칙 때문에 J2 10°, J3·J4·J6 0°, J5 ±93°인 두 목표도 거부됐다. 해당 두 출발을 별도 FCL과 전원 검사 뒤 목록에 추가했다. 두 경로는 각각 21.148초, 물건 41.488 mm 이상, 사람 80.463 mm 이상이었다. 60판의 목표에는 J5·J6 회전이 없었으므로 이 경계 시험과 60판 결과를 구분한다.

외형·부품·STEP, 간격과 시간 기준은 변경하지 않았다. 당시 모의 장면에서 검증한 정확한 출발각은 기존 표 48개와 추가 표 108개다. [후속 확인](D13_outage.md)에서는 소수각 20개를 더해 세 표에 총 176개다. 임의 각도에서 복귀 가능하다는 의미는 아니다.

## 재현

`candidates.csv`에서 숫자 이름은 수정 전 순차 방식, `near_`는 변경한 J5 출발을 병행 방식으로 검사한 행이다. `diagnose.csv`에서 `_start`는 물건·사람 간격(mm), 자기 충돌, 최근접 물건, 정적 토크 비율을 담는다. 마지막 185 행은 수정 경로다. `--near-before`는 비교 전용이며 실행 승인에 쓰지 않는다. 저장소 루트에서 새 폴더로 재현한다.

```sh
out=$(mktemp -d)
for i in 0 1 2 3
do
    uv run --with python-fcl python scripts/final/check_descent.py --recheck --current "$i" >> "$out/candidates.csv"
done
uv run --with python-fcl python scripts/final/check_descent.py --near-before --current > "$out/near_before.csv"
uv run --with python-fcl python scripts/final/check_descent.py --diagnose --current > "$out/diagnose.csv"
uv run --with python-fcl python scripts/final/check_descent.py --outside > "$out/outside.csv"
uv run --with python-fcl python scripts/final/check_descent.py --wrist-limits > "$out/limits.csv"
uv run --with python-fcl python scripts/final/check_descent.py --eyes > "$out/eyes.txt"
uv run python scripts/final/check_descent_bank.py --current > "$out/current.txt"
uv run python scripts/final/check_descent_bank.py --supplement > "$out/supplement.txt"
uv run python scripts/final/check_descent_bank.py --wrist-limits > "$out/limits_bank.txt"
uv run python scripts/final/recheck_routes.py "$out" > "$out/table.csv"
diff config/return_recheck.csv "$out/table.csv"
uv run python scripts/final/review_230.py > "$out/plans.csv"
uv run python scripts/eval30.py --day13 --out "$out/episodes"
uv run python scripts/day13_report.py "$out/episodes"
uv run pytest -q
```
