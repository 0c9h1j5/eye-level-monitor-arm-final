"""웹캠 시야 확인(7일차 센서 준비). 작성 최현준.

장면 keyframe 5개마다 cam_webcam의 시야 안에 눈(user_eye)과 양쪽 어깨(user_shoulder_l·r)가 들어오는지 각도로 잰다.
카메라 앞쪽(-z축)에서 점까지의 가로·세로 각도를 구하고, 수직 시야각 fovy와 화면 비율(기본 640×480)로 정한 반각과 비교한다.
사용: uv run python scripts/check_webcam.py [scenes/desk.xml] [가로 픽셀 세로 픽셀]
"""
import sys

import mujoco
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else "scenes/desk.xml"
w, h = (int(sys.argv[2]), int(sys.argv[3])) if len(sys.argv) > 3 else (640, 480)
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]
POINTS = ["user_eye", "user_shoulder_l", "user_shoulder_r"]

m = mujoco.MjModel.from_xml_path(path)
d = mujoco.MjData(m)
if "cam_webcam" not in {m.camera(i).name for i in range(m.ncam)}:
    print("cam_webcam이 없다: 외형 4차 장면은 모니터 위 카메라(cam_monitor)와 받침 카메라(cam_base) 2대다(cam_webcam은 없다) → scripts/check_basecam.py")
    sys.exit(2)
cam = m.camera("cam_webcam")
half_v = np.radians(m.cam_fovy[cam.id]) / 2
half_h = np.arctan(np.tan(half_v) * w / h)
print(f"cam_webcam fovy {m.cam_fovy[cam.id]:.0f}° · 화면 {w}×{h} → 반각 세로 {np.degrees(half_v):.1f}° 가로 {np.degrees(half_h):.1f}°")

worst = 9.0
for i, k in enumerate(KEYS):
    mujoco.mj_resetDataKeyframe(m, d, i)
    mujoco.mj_forward(m, d)
    pos, R = d.cam_xpos[cam.id], d.cam_xmat[cam.id].reshape(3, 3)      # R의 열 = 카메라 x·y·z축(월드 좌표)
    parts = []
    for name in POINTS:
        v = R.T @ (d.site(name).xpos - pos)                          # 카메라 좌표(앞 = -z)
        depth = -v[2]
        ah, av = np.degrees(np.arctan2(v[0], depth)), np.degrees(np.arctan2(v[1], depth))
        margin = min(np.degrees(half_h) - abs(ah), np.degrees(half_v) - abs(av))   # 시야 가장자리까지 남은 각도(음수면 밖)
        worst = min(worst, margin) if depth > 0 else -9.0
        parts.append(f"{name[5:]} 가로 {ah:+.1f}° 세로 {av:+.1f}° 여유 {margin:+.1f}°")
    print(f"{k:<13} " + " | ".join(parts))
print("전체 최소 여유", f"{worst:+.1f}°", "→ 5개 자세 모두 눈·어깨가 시야 안" if worst > 0 else "→ 시야 밖이 있음")
sys.exit(0 if worst > 0 else 1)
