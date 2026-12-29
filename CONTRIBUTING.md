# 작업 규칙 — 눈높이 자동 모니터암

이 저장소에서 코드를 고칠 때 지킬 규칙이다. 설계 근거는 번호 문서(D01~D09)에 있고, 자리 배치는 [docs/D10_structure.md](docs/D10_structure.md)를 따른다.

## 구조와 층

- 새 파일은 구조 대응표의 층 폴더에 둔다: `src/eye_level_arm/{perception,decision,control,safety,logging,io}/`. 주고받는 값은 `src/eye_level_arm/interfaces.py`만으로 주고받는다.
- 감지는 행동을 직접 부르지 않는다. 실행기와 판단 층이 행동을 호출한다. 안전 층의 scene_gap.py는 예외로 MuJoCo를 직접 읽고 control.motion.trapezoid_state를 지연 가져온다. 반대로 control.motion은 표 밖 J1 회전 경로에서 scene_gap.yaw_path_clear를 부르고, 화면 앞쪽 여유 계산에는 safety.safety.front_margin_mm를 쓴다. 외접 상자 치수와 표본 간격은 이 모듈 내부에 둔다. 고정 장면과 기록 재생용이며 실시간 감시는 미연결이다.
- MuJoCo 직접 접근은 연결·감지 층과 [장면 검사 예외](docs/spec/safety_scene_gap.md)를 따른다. 모듈 내부 표본 간격과 치수 이외의 새 설정은 config에 둔다.
- 모델은 `models/`, 장면은 `scenes/`, 설정값은 `config/`에 둔다.

## 명세 먼저

- 모듈 코드를 새로 쓰거나 고치기 전에 `docs/spec/<층>_<파일>.md` 명세를 먼저 쓴다. 양식은 `docs/spec/_template.md`를 쓴다.
- 명세 한 줄마다 근거 설계 문서와 확인할 시험을 적는다. 시험이 없으면 지어내지 말고 "없음"으로 적는다.
- 코드를 받은 뒤에는 명세로 점검한다. 점검표는 `docs/spec/<층>_<파일>_check.md`에 남긴다.

## 숫자는 config에서

- 크기·속도·거리·시간 같은 숫자는 코드에 박지 않는다. `config/*.toml`에 먼저 넣고 코드가 읽는다. 지금 설정 모음은 `config/arm.toml`이다.
- 숫자를 바꿀 때는 출처 문서(D06·D06-3·D08 등)를 함께 확인하고, 시험이 그 숫자에 묶여 있으면 시험을 먼저 본다.

## 시험

- 구현을 맡은 사람은 시험 파일의 값과 단언을 고치지 않는다. 폴더 이동으로 깨지는 import와 경로만 고친다.
- 시험은 수준별 폴더에 둔다: `tests/unit/`·`tests/fsm/`·`tests/integration/`·`tests/system/`.
- 임시 실행 결과는 올리지 않는다. 시드 0, v0.9 평가, 13일차 검산 자료는 재현용으로 보관한다. 추가 실행은 별도 경로에 저장한다. 데모는 `--out`과 `--logs`를 모두 보관본과 다른 경로로 지정한다. `scripts/eval30.py`의 출력 경로는 `--out`으로 아직 없는 폴더를 지정한다. 평가에는 `--logs` 옵션이 없다. 문서에 쓰는 그림은 `docs/img/generated/<스크립트>/`에 둔다.

## 환경

- 버전은 이 파일에 박지 않는다. `pyproject.toml`의 고정값과 [D02-2 개발 환경 명세](docs/D02-2_env.md)에서 읽는다 (작성 시점 기준: Python 3.14.9 실행 환경, MuJoCo 4.1.0 고정. 강의실 PC의 MuJoCo 3.17.0 환경에서는 확인하지 않았다).
- 의존성은 `pyproject.toml`과 `uv.lock`으로 고정한다. `uv sync` 뒤에 `uv run pytest -q`로 확인한다.

## 문서

- 번호 문서(D01~D09)의 파일 이름과 위치(`docs/` 바로 아래)는 바꾸지 않는다. 내용을 고칠 때는 문서 안 "바뀐 기록"에 판을 올린다.
- 링크가 깨지지 않게 한다. 고친 뒤에는 `uv run python scripts/check_links.py`를 돌린다.
- 커밋 메시지·PR·문서에 작업 도구나 서명 줄 같은 흔적을 남기지 않고 사람 개발자 말투로 쓴다.

## 커밋과 버전

`uv sync`로 개발용 Commitizen을 설치한다. 바꾼 파일을 `git add`로 고른 뒤 `uv run cz commit`에서 유형을 선택하고 변경 내용을 한국어로 적는다. 직접 쓴 제목은 `uv run cz check -m "fix: 하강 거부 뒤 대기 상태로 전환"`처럼 확인한다.

- `feat: 손바닥 승인 동작 추가`
- `fix: 하강 거부 뒤 대기 상태로 전환`
- `docs: 평가 기록 읽는 법 보완`

버전은 세 자리로 관리한다. 겉모양이나 구조가 크게 바뀌면 앞자리, 기능이 늘면 가운데 자리, 오류나 글을 고치면 끝자리를 올린다. 올린 자리의 오른쪽은 0으로 돌린다.

`pyproject.toml`의 `[project].version`을 바꾸고 `uv lock`으로 잠금 파일을 맞춘다. [변경 기록](CHANGELOG.md)을 갱신하고 `uv run cz version --project`로 버전을 확인한다. 태그는 검토가 끝난 뒤 버전 앞에 `v`를 붙여 만든다.
