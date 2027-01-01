# D14. 1.1.0 검토안의 입력과 시험 범위

기준은 v1.0.2 (d7ac676)다. [실행 순서](D19_review.md)와 [시험 결과](../logs/v110/)를 함께 본다. 실행 대상은 파일과 MuJoCo다. 실제 카메라와 구동기 연결은 없다.

## 기준 실행과 새 실행의 차이

| 단계 | v1.0.2 | 검토안 |
|---|---|---|
| 사람 | [Scenario.sample](../src/eye_level_arm/run.py)이 눈과 어깨에 작은 난수를 추가하고 [read_person](../src/eye_level_arm/perception/perception.py)이 PersonState를 만든다. 손바닥은 대본 펄스다. | [video, features, locate](../src/eye_level_arm/review/vision.py)가 OpenCV 파일 프레임에 MediaPipe Tasks 세 개를 적용한다. 보정된 깊이가 있어야 좌표를 만든다. |
| 판단 | [Fsm.step](../src/eye_level_arm/decision/fsm.py)이 전원, 단축키, 장애물, 주먹, 승인과 자세 전이를 처리한다. | [Replay.tick](../src/eye_level_arm/review/loop.py)이 같은 FSM에 매 2 ms마다 관측을 넣는다. 자료가 끊기면 별도로 정지 입력을 건다. |
| 이동 | [plan_move](../src/eye_level_arm/control/motion.py)가 연동과 정지 토크를 검사한다. [Executor](../src/eye_level_arm/run.py)가 사다리꼴 목표각 또는 150 ms 감속 명령을 낸다. | 같은 함수가 만든 후보 경로를 깊이 지도와 비교하고, 이동 중 지도가 갱신될 때도 다시 검사한다. |
| 물리 | [ArmSim.step](../src/eye_level_arm/io/sim.py)은 중력 보상, 점성 0.5, 위치 서보와 implicitfast 적분을 쓴다. | 같은 질량, 반사 관성, 중력 보상에 동일 출력 제한을 둔다. 엔코더 각과 속도, 화면 중심을 다시 읽는다. |
| 충돌 | [scene_gap](../src/eye_level_arm/safety/scene_gap.py)과 [eval_gap](../scripts/eval_gap.py)이 별도 장면에서 10 Hz 외접 상자 간격을 채점한다. | [estimate](../src/eye_level_arm/review/depth.py)는 깊이 배열만 받는다. 가상 물체 생성 위치는 채점할 때만 다시 쓴다. |

기존 [judge](../src/eye_level_arm/logging/judge.py)의 거리 0.50~0.70 m, 시선 기준 오차 ±30 mm, 1초 연속 만족 구간의 첫 진입과 6초 판정은 그대로다. 쉬기 출발은 기한 평가에서 제외된다. 새 경로의 첫 맞춤 시간은 참고값이다. 앉기, 기대기, 서기와 키별 내림 예외는 기존 제어 모듈을 공유한다. 등록값과 대본으로 미리 보정하는 서기 추종의 전체 동등성은 별도로 판단해야 한다.

## 자료 출처와 분리

[review_assets.py](../scripts/review_assets.py)에 내려받는 URL과 SHA-256을 고정했다. 원본과 합성 영상은 Windows 전용 results/assets 안에서만 쓴다. 이 폴더는 Git에서 제외된다. 시험 결과에는 집계와 시각만 남기며 얼굴 원본이나 얼굴 특징 좌표는 넣지 않는다.

| 용도 | 자료와 제작자 | 이용 조건 |
|---|---|---|
| 개발용 사진 | [Right Hand Palm](https://commons.wikimedia.org/wiki/File:Right_Hand_Palm.png), Eyefive45 | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) |
| 개발용 사진 | [Clenched fist](https://commons.wikimedia.org/wiki/File:Clenched_fist.jpg), Genusfotografen & Wikimedia Sverige | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) |
| 개발용 사진 | [NASA 우주인 자료](https://scikit-image.org/docs/stable/api/skimage.data.html#skimage.data.astronaut), scikit-image 0.24.0 | 미국 NASA 공개 자료, public domain |
| 별도 실제 영상 | [Rock, Paper, Scissors](https://commons.wikimedia.org/wiki/File:Rock,_Paper,_Scissors.webm), Marcos Gonzalez | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| 별도 실제 영상 | [Gedankenspiel, Fist Bump statt Handschlag](https://commons.wikimedia.org/wiki/File:Gedankenspiel,_Fist_Bump_statt_Handschlag_-_Tagesschau.webm), Tagesschau ARD | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) |

사진은 크기, 좌우 반전, 배치를 바꿔 [프레이밍 비교](../scripts/review_calibrate.py)와 [합성 파일](../scripts/review_composite.py)에 사용했다. 같은 사진을 반복한 프레임은 독립 표본으로 세지 않는다. 두 영상은 재학습과 이득 조정에 사용하지 않았다. [review_trials](../scripts/review_trials.py)의 특징점, 신호, 지연, 물체와 대본은 모의 입력이다. 사람의 실제 의도와 동기 깊이 정답은 공개 영상에 없다. 모델 학습은 하지 않았다.

[Gesture Recognizer](https://ai.google.dev/edge/mediapipe/solutions/vision/gesture_recognizer), [Face Landmarker](https://ai.google.dev/edge/mediapipe/solutions/vision/face_landmarker), [Pose Landmarker Lite](https://ai.google.dev/edge/mediapipe/solutions/vision/pose_landmarker)는 Google의 float16 v1 번들을 사용한다. 원본 모델은 저장소에 포함하지 않는다. 구성 모델별 이용 조건은 각 모델 카드에서 확인한다.

### 회귀용 네 동작과 별도 검증용 두 사진

| 동작 | 원본 | 조건 |
|---|---|---|
| 주먹 사진 A | [Closed fist](https://commons.wikimedia.org/wiki/File:Closed_fist.jpg), Cedar Tree | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) |
| 주먹 사진 B | [Rock-paper-scissors (rock)](https://commons.wikimedia.org/wiki/File:Rock-paper-scissors_(rock).png), Fluff 촬영, Sertion 편집 | [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/) |
| 컵 사진 | [Closeup of hands holding open novel and coffee cup](https://commons.wikimedia.org/wiki/File:Closeup_of_hands_holding_open_novel_and_coffee_cup_(41535382581).jpg), Rawpixel Ltd | [CC BY 2.0](https://creativecommons.org/licenses/by/2.0/) |
| 타자 영상 | [Speed typing with dvorak](https://commons.wikimedia.org/wiki/File:Speed_typing_with_dvorak.webm), Enteryourname0000 | [CC0](https://creativecommons.org/publicdomain/zero/1.0/) |
| 독립 주먹 사진 | [Fist picture](https://commons.wikimedia.org/wiki/File:Fist_picture.jpg), leunix | [CC BY-SA 2.0](https://creativecommons.org/licenses/by-sa/2.0/) |
| 독립 타자 사진 | [Typing hands](https://commons.wikimedia.org/wiki/File:Typing_hands.jpg), Medea7 | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |

기존 타자 영상으로 보조 규칙을 조정했다. 새 두 사진은 임계값 결정에 사용하지 않았다. 원본은 전용 폴더에서 추론에만 쓰고 재배포하지 않았다.

[review_actions.py](../scripts/review_actions.py)는 파일 설명에 근거해 각 사진을 한 건, 연속 타자 영상 전체를 한 건으로 본다. 타자 한 번마다 따로 세지 않는다. 모든 자료를 심층 신경망의 손 검출부에 넣고, 같은 출력에서 기본 분류와 보조 정지 결정을 비교한다. 검출이 안 된 주먹도 누락에 포함한다. 일상 동작의 정지 신호는 실제 팔을 움직이지 않은 상태에서 판단한 오정지 후보이다.

Google의 [FaceMesh V2 모델 카드](https://storage.googleapis.com/mediapipe-assets/Model%20Card%20MediaPipe%20Face%20Mesh%20V2.pdf)와 [BlazePose GHUM 3D 모델 카드](https://storage.googleapis.com/mediapipe-assets/Model%20Card%20BlazePose%20GHUM%203D.pdf)는 Apache 2.0을 명시한다. 개별 구성품의 표시를 전체 번들의 재배포 허가로 확대하지 않았다.
