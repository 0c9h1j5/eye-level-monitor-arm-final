"""최종 외형 모델 v14의 세 자세 도달 추정(6일차 기구 설계 확인). 작성 최현준.

MJCF가 아직 없어 J2·J3·J4가 같은 수평축(X)이라는 점을 이용해 옆면(y·z) 평면 사슬로 계산한다.
- 관절 원점(영점, mm): J2 (0, 174), J3 (0, 539), J4 (−235, 539), J5 (−281, 572), J6 (−333, 553). 출처 v14 조인트 표.
- 화면 중심은 J6 축 위에 있다고 가정한다. J1 축은 책상 뒤 끝에서 145 mm 앞(걸쇠 끝선 Base_End_Y)에 둔다.
- 관절 범위는 config/arm.toml의 [joint]를 읽는다. 1° 격자 탐색이다.
- 눈 위치는 장면 scenes/desk.xml의 키프레임(sit·recline·stand)에서 읽는다.
화면 수직 조건은 J2 + J3 + J4 = 0이다. 기대기는 시선 32° 위, 화면은 시선에 수직(±10°, R-14)으로 본다.
결과는 추정이며 최종 MJCF의 역기구학으로 다시 확인해야 한다(D06-3).
"""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eye_level_arm.config import load_config  # noqa: E402

J = load_config()["joint"]
DESK_TOP, DESK_BACK, J1_FROM_BACK, DESK_Z_MODEL = 0.72, 0.35, 0.145, 5.5
CHAIN = [(0, 365), (-235, 0), (-46, 33), (-52, -19)]  # J2→J3, J3→J4, J4→J5, J5→J6 (mm)
RECLINE_GAZE_DEG, TILT_TOL_DEG = 32, 10


def centre(q2, q3, q4):
    """관절각(deg) → (J1 축에서 사용자 쪽 수평 거리 m, 책상면 위 높이 m), 화면 기울기 deg."""
    y, z, a = 0.0, 174.0, 0.0
    for (vy, vz), joint in zip(CHAIN, (q2, q3, q4, None)):
        if joint is not None:
            a += math.radians(joint)
        c, s = math.cos(a), math.sin(a)
        y, z = y + vy * c - vz * s, z + vy * s + vz * c
    return -y / 1000, (z - DESK_Z_MODEL) / 1000, math.degrees(a)


def reachable(tilt_ok):
    pts = []
    for q2 in np.arange(J["j2_min_deg"], J["j2_max_deg"] + 1e-9, 1.0):
        for q3 in np.arange(J["j3_min_deg"], J["j3_max_deg"] + 1e-9, 1.0):
            for q4 in np.arange(J["j4_min_deg"], J["j4_max_deg"] + 1e-9, 1.0):
                if tilt_ok(q2 + q3 + q4):
                    pts.append(centre(q2, q3, q4)[:2])
    return np.array(pts)


def main():
    m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    d = mujoco.MjData(m)
    eye_id = m.site("user_eye").id
    j1_y = DESK_BACK - J1_FROM_BACK
    upright = reachable(lambda a: abs(a) <= TILT_TOL_DEG)
    print(f"화면 기울기 ±{TILT_TOL_DEG}°: 화면 중심 책상면 위 {upright[:, 1].min():.3f}~{upright[:, 1].max():.3f} m, "
          f"J1 축 앞 {upright[:, 0].min():.3f}~{upright[:, 0].max():.3f} m")
    for key, gaze in (("sit", 0), ("stand", 0), ("recline", RECLINE_GAZE_DEG)):
        mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
        mujoco.mj_forward(m, d)
        eye = d.site_xpos[eye_id]
        fwd, up = j1_y - eye[1], eye[2] - DESK_TOP
        pts = upright if gaze == 0 else reachable(lambda a: abs(abs(a) - gaze) <= TILT_TOL_DEG)
        g = math.radians(gaze)
        miss = min(np.hypot(pts[:, 0] - (fwd - dist * math.cos(g)), pts[:, 1] - (up + dist * math.sin(g))).min()
                   for dist in np.arange(0.50, 0.7001, 0.01))
        print(f"{key}: 눈 책상면 위 {up:.3f} m, J1 축에서 {fwd:.3f} m, 0.50~0.70 m 목표까지 최소 {miss * 1000:.0f} mm 모자람")


if __name__ == "__main__":
    main()
