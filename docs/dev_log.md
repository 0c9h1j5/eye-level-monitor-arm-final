# 개발 기록 — 눈높이 자동 모니터암

04 Development · 작성 최현준 · 검토 최현준 · 10일차 (2026-12-17)

기준선: `uv run pytest -q` 170 passed, 0 failed. 링크 검사 0건 실패. 아래 작업 뒤에도 같은 결과인지 단계마다 확인했다.

| 모듈 | 테스트 | 요청 | 첫 결과 | 검토에서 본 것 | 조치 |
|---|---|---|---|---|---|
| 링크 검사 `scripts/check_links.py` | 기준선 링크 검사 | 문서의 상대 링크가 전부 열리는지 검사하는 스크립트를 만들어 기준선으로 둔다 | 문서 33개 파일, 링크 실패 0건 | 앵커(#조각)는 경로 존재만 본다. 코드 안의 경로 표기는 검사하지 않는다 | 그대로 두고 폴더를 옮길 때마다 실행했다 |
| 그림·영상 정리 | 링크 검사, 스크립트 실행 | 그림은 `docs/img/generated/<스크립트>/`, 영상은 `docs/media/generated/demo_motion/`, 손그림은 `docs/img/manual/`로 나눈다. 스크립트 출력 경로도 그 자리로 바꾼다 | 옮긴 파일 52개(그림 48·영상 4). `render_scene`·`plot_reach`·`demo_motion`·`build_scene`은 새 위치에 파일이 생겼다. `build_scene_look`은 실행이 실패했다 | `build_scene_look`의 `KeyError: 'Monitor_Arm_v3'`는 고치기 전 코드에서도 같은 지점에서 실패했다(기존 문제) | 스크립트 동작은 바꾸지 않고 경로만 고쳤다. 실패는 그대로 적었다. 누가 만들었는지 모르는 그림은 없었고, 출처가 있는 그림은 전부 만든 스크립트 폴더에 넣었다 |
| 문서 분류 | 링크 검사 | 번호 문서는 이름·위치 그대로, 참고 설명은 `docs/reference/`, 루트 README는 입구만, 긴 설명은 `docs/README.md` 문서 지도로 | 옮긴 참고 파일 11개. 링크 실패 0건 | 번호 문서의 "바뀐 기록"에 남은 옛 경로는 당시 기록이라 그대로 뒀다. 본문의 현재 경로 표기만 새 자리로 고쳤다 | D 번호 문서의 내용은 고치지 않고 링크 경로만 갱신했다 |
| `src/`·`tests/` 이동 | `uv run pytest -q` (기준선 170개) | 구조 대응표대로 `src/eye_level_arm/<층>/`와 `tests/<수준>/`을 만든다. 기존 파일은 위치와 import만 고친다 | 첫 실행 168 passed, 2 failed. 실패는 `scripts/check_paths.py`가 새 패키지를 못 찾는 것이었다 | 직접 실행하는 스크립트에는 pytest의 `pythonpath` 설정이 닿지 않았다 | `check_paths.py`에 `src/`를 경로에 넣는 줄을 되돌려 넣었다. 다시 170 passed. `posture.py`는 감지 층, `install.py`는 행동 층에 두었다(근거는 structure.md) |
| 명세 | `uv run pytest -q`, 코드 대조 | D09 모듈 표의 다섯 묶음(posture, target·ik, safety의 `encoder_fault`, install의 `balance_advice`, fsm·logger) 명세 초안을 쓴다. 규칙마다 확인 테스트를 적고 없으면 없다고 적는다 | fsm 점검에서 S0·S3 진행·S4·S6~S9 전이와 TR-08이 코드에 없다는 것이 나왔다 | 명세의 규칙 중 시험이 없는 것이 많았다(U-02·U-04·U-05·U-12·U-15 등은 D04 계획만 있고 시험 파일이 없다) | 시험을 지어내지 않았다. 없는 규칙은 "없음"으로 적고, fsm 점검표는 `docs/spec/decision_fsm_check.md`에 남겼다 |

오늘 상태: 시험 170 passed, 0 failed로 기준선과 같다. 링크 검사는 실패 0건이다.
배운 것: 스크립트를 직접 실행할 때와 pytest로 실행할 때 경로 환경이 달라 import가 깨지는 것을 찾았다. 명세를 먼저 쓰니 시험이 없는 규칙이 드러났다.
