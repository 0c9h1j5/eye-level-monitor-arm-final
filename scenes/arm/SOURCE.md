# 모니터암(V3) 원본

- 저장소: 이전 작업 저장소 `monitor-arm-class-submission` (이 저장소와 같은 상위 폴더에 따로 받아 둔 사본)
- 파일: `models/monitor_arm_v2.xml` (브랜치 `0c9h1j5/day6-mechanism`)
- 커밋: `38dccffda9243c3d977405cd32c0870de7a6bedc`
- 가져온 것: `arm_base` 몸체와 그 아래(관절 j1~j6, `tip` 표시점)

## 원본에서 바꾼 곳 (`monitor_arm.xml`)

1. 원본의 `desk_top` geom, 원본 모니터(`monitor_panel`, `monitor_screen`)는 쓰지 않았다. 손끝(`monitor_mount`)에는 우리 `scenes/monitor.xml`의 `monitor` 몸체(5.0 kg)를 `include`로 단다. `tip`은 새 모니터 앞면 가운데(0, -0.075, -0.00685)로 옮겼다.
2. 베이스 축을 (x -0.25, y 0.27, 책상면 z 0.72)로 두었다(원본과 같다).
3. 모든 팔 몸체에 `gravcomp="1"`, 관절에 `damping="3" armature="0.02"`를 더했다.
4. 원본 팔 geom은 충돌이 꺼져 있었다. `contype="2" conaffinity="5"`로 켜서 월드(책상·물건, contype 1)와 사람 몸(contype 4)에는 부딪히고 팔끼리는 부딪히지 않게 했다. 모니터 geom도 같다. (처음에는 conaffinity를 0으로 적고 "월드와만 충돌"이라 설명했지만, MuJoCo는 두 geom의 contype과 conaffinity를 서로 맞대 `(ct_A & ca_B) | (ct_B & ca_A)`가 0이 아닐 때만 접촉을 만든다. 0이면 월드의 1/1 geom과 부딪히지 않아 접촉이 0개였다.)
5. 위치 구동기(`position`) 6개를 `<actuator>`에 더했다.
6. `<compiler angle="radian" autolimits="true"/>` 한 줄을 더했다. 이 줄이 없으면 파일을 따로 열 때 라디안 값이 도(degree)로 읽혀 관절이 ±3° 안에 잠기고 하우징이 서 있지 않았다(`desk.xml`에 넣을 때만 정상이었다).
7. 손목 J5 범위는 원본(±210°) 그대로다. 장면 keyframe의 j5 = -3.326 rad가 이 범위 안이어야 하기 때문이다. `models/`의 v1·v2·v3는 ±150°다.
