"""최종 외형 모델의 세 자세 도달 추정(6일차 기구 설계 확인). 작성 최현준.

MJCF가 아직 없어 J2·J3·J4가 같은 수평축(X)이라는 점을 이용해 옆면(y·z) 평면 사슬로 계산한다(J1·J5·J6 = 0).
- 관절 원점(영점, mm): J2 (0, 239), J3 (0, 604), J4 (−235, 604), J5 (−281, 637), J6 (−333, 618). 출처 models/final/monitor_arm_joints.txt.
  받침을 35 mm, 기둥을 30 mm 높인 최종 치수다. 이전(J2 174 mm) 값은 J2_Z_MM만 바꿔 다시 낼 수 있다.
- 화면 기준점 두 가지: J6 원점, 화면 패널 앞면(J6 원점에서 화면 법선 방향 52.9 mm, STEP Monitor_Panel).
- J1 축 위치 두 가지: 걸쇠 바깥면(책상 뒤 끝에서 145.0 mm)과 안쪽면(134.0 mm)이 책상 끝에 닿는 경우.
- 판정: R-01 눈–화면 거리(설정 alignment.min_m~max_m)를 먼저 만족한 후보 중 R-02 높이 오차 최솟값.
  앉기·서기는 화면 기울기(J2+J3+J4) ±10°, 기대기는 시선 32° 위에 맞춰 +32° ±10°(화면이 아래를 향하는 부호).
- 관절 범위는 config/arm.toml [joint], 0.5° 격자. 충돌·관절 연동 조건·J1·J5·J6은 보지 않는 감도 분석이다.
결과는 추정이며 최종 MJCF의 역기구학과 경로 검사로 다시 확인해야 한다(D06-3).
"""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eye_level_arm.config import load_config  # noqa: E402

CFG = load_config()
J, ALIGN = CFG["joint"], CFG["alignment"]
DESK_TOP, DESK_BACK, DESK_Z_MODEL = 0.72, 0.35, 5.5       # scenes/desk.xml(고정 책상 0.72 m, 사용자 1명), 모델 Desk_Z
J2_Z_MM = 239.0                                             # J2 축 높이(모델 좌표), models/final/monitor_arm_joints.txt
CLAMP_FACES_M = {"걸쇠 바깥면": 0.145, "걸쇠 안쪽면": 0.134}  # Base_End_Y 145.017, 안쪽 134.017 mm
SCREEN_REF_MM = {"J6 원점": 0.0, "패널 앞면": 52.9}
RECLINE_GAZE_DEG, TILT_TOL_DEG, STEP_DEG = 32, 10, 0.5


def grid():
    r = lambda lo, hi: np.radians(np.unique(np.append(np.arange(lo, hi + 1e-9, STEP_DEG), hi)))  # 상한 포함
    q2, q3, q4 = np.meshgrid(r(J["j2_min_deg"], J["j2_max_deg"]), r(J["j3_min_deg"], J["j3_max_deg"]),
                             r(J["j4_min_deg"], J["j4_max_deg"]), indexing="ij")
    return q2.ravel(), q3.ravel(), q4.ravel()


def screen_points(off_mm):
    """옆면 사슬: (J1 축에서 사용자 쪽 수평 거리 m, 책상면 위 높이 m, 화면 기울기 deg)."""
    q2, q3, q4 = grid()
    y, z = np.zeros_like(q2), np.full_like(q2, J2_Z_MM)
    a = np.zeros_like(q2)
    for (vy, vz), dq in (((0, 365), q2), ((-235, 0), q3), ((-46, 33), q4), ((-52 - off_mm, -19), None)):
        if dq is not None:
            a = a + dq
        c, s = np.cos(a), np.sin(a)
        y, z = y + vy * c - vz * s, z + vy * s + vz * c
    return -y / 1000, (z - DESK_Z_MODEL) / 1000, np.degrees(a)


def best_error(fwd, height, tilt, eye_fwd, eye_up, gaze_deg):
    g = math.radians(gaze_deg)
    ok = np.abs(tilt - gaze_deg) <= TILT_TOL_DEG
    dy, dz = eye_fwd - fwd, height - eye_up                # 눈에서 화면까지(사용자 반대쪽 +)
    dist = np.hypot(dy, dz)
    ok &= (dist >= ALIGN["min_m"]) & (dist <= ALIGN["max_m"])
    if not ok.any():
        return None
    # R-02: 앉기·서기는 높이 차, 기대기는 시선 선에서 벗어난 거리
    err = np.abs(dz) if gaze_deg == 0 else np.abs(-dy * math.sin(g) + dz * math.cos(g))
    return float(err[ok].min() * 1000)


def main():
    m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    d = mujoco.MjData(m)
    eyes = {}
    for key in ("sit", "stand", "recline"):
        mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
        mujoco.mj_forward(m, d)
        eyes[key] = d.site_xpos[m.site("user_eye").id].copy()
    print(f"R-01 {ALIGN['min_m']:.2f}~{ALIGN['max_m']:.2f} m를 먼저 지킨 후보의 R-02 최소 오차(mm), 허용 {ALIGN['error_mm']} mm")
    for ref, off in SCREEN_REF_MM.items():
        pts = screen_points(off)
        for face, back in CLAMP_FACES_M.items():
            j1_y = DESK_BACK - back
            row = []
            for key, gaze in (("sit", 0), ("stand", 0), ("recline", RECLINE_GAZE_DEG)):
                e = eyes[key]
                err = best_error(*pts, j1_y - e[1], e[2] - DESK_TOP, gaze)
                row.append(f"{key} {'후보 없음' if err is None else f'{err:.1f}'}")
            print(f"{ref}, {face}: " + " · ".join(row))


if __name__ == "__main__":
    main()
