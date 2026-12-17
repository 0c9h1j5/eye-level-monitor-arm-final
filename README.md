# 눈높이 자동 모니터암

자세가 바뀌어도 화면이 눈높이·거리를 스스로 맞추는 것을 MuJoCo로 입증한다.

새싹 로보틱스 SW 운영 팀프로젝트 저장소다.

## 폴더

| 폴더 | 들어갈 것 |
|---|---|
| `docs/` | 산출물 문서(D번호_이름.md), 문서 지도(`README.md` 이 폴더에 있음), 그림 `img/`, 데모 영상 `media/`, 참고 문서 `reference/`, 모듈 명세 `spec/` |
| `config/` | 설정값 모음(`*.toml`) |
| `models/` | 모니터암 모델. 기준은 외형 4차 `monitor_arm_v4.xml` |
| `scenes/` | MuJoCo 장면 XML |
| `src/` | 로봇 프로그램 (`eye_level_arm/` 패키지, 층 폴더로 나눔) |
| `tests/` | 시험 (`unit/`·`fsm/`·`integration/`·`system/` 수준별 폴더) |
| `scripts/` | 확인 코드와 그림·영상 만드는 코드 (목록은 `scripts/README.md`) |
| `logs/` | 실행 기록, 구현 요청 기록 |
| `results/` | 실행 결과 (저장소에 올리지 않는다) |
| `blender/` | 외형 렌더용 Blender 장면과 스크립트 |

## 문서 지도

문서 전체 목록과 설치·설계 설명은 [docs/README.md](docs/README.md)에 있다.

- 구조 설계와 개발 기준: [D09](docs/D09_development.md)
- 구조 대응표: [docs/structure.md](docs/structure.md)
- 산출물 목록: [D02-1](docs/D02-1_register.md)

## 실행법

```bash
uv sync
# 장면 열기 (맥은 python 대신 mjpython)
uv run mjpython -m mujoco.viewer --mjcf=scenes/desk.xml
# 시험
uv run pytest -q
```
