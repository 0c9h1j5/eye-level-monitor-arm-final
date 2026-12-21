# D02-2 개발 환경 명세 — 눈높이 자동 모니터암

D02-2 · 개발 환경 명세 · 작성 최현준 · 검토 최현준 · 상태 작성 · v0.2 · 2026-12-03 · 모든 설계·개발은 이 환경을 기준으로 한다

<table>
<tr><th width="160" align="left">항목</th><th width="720" align="left">내용</th></tr>
<tr><td>운영 체제</td><td>macOS 27.2 (MacBook, Apple M4)</td></tr>
<tr><td>파이썬 환경</td><td>uv 0.12.13, Python 3.14.9, 저장소의 <code>pyproject.toml</code></td></tr>
<tr><td>시뮬레이터</td><td>MuJoCo 4.1.0 (ROS는 쓰지 않는다)</td></tr>
<tr><td>주요 라이브러리</td><td>numpy 2.5.5, pillow 13.0.0(그림), imageio-ffmpeg 0.8.2(영상), pytest 9.2.0(시험)</td></tr>
<tr><td>모델 파일</td><td>MJCF (MuJoCo 4.1 문법)</td></tr>
<tr><td>코드 작성</td><td>코드 작성 보조 도구와 별도 검토 도구를 쓰고, 결과는 최현준이 확인한다</td></tr>
<tr><td>저장소</td><td>GitHub <a href="https://github.com/0c9h1j5/eye-level-monitor-arm">0c9h1j5/eye-level-monitor-arm</a></td></tr>
</table>

교안 공통 표(Windows · MuJoCo 3.17.0)와 다른 이유: 1일차에 MuJoCo 최신판으로 정했고, 맥북에서 개발한다.

강의실 PC(Windows · MuJoCo 3.17.0)에서는 확인하지 않았고, 제출은 이 환경(macOS · MuJoCo 4.1.0) 기준이다.

## 왜 설계 초기에 적어 두나

모델 파일 문법, 함수의 입력·출력 형식, 테스트 실행 방법이 모두 이 환경을 따른다. 구현을 맡길 때도 이 표를 함께 준다.

## 확인 방법

```
uv run python -c "import mujoco, numpy, sys; print(mujoco.__version__, numpy.__version__, sys.version.split()[0])"
```

`4.1.0 2.5.5 3.14.9`가 나오면 이 표와 같다.

## 바뀐 기록

- v0.2: 강의실 PC(Windows · MuJoCo 3.17.0)에서 확인하지 않았고 제출은 이 환경 기준이라는 한 줄을 더했다. 첫 줄 이름을 D02-2로 맞췄다.
