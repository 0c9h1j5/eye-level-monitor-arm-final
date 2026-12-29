"""역기구학(최종 외형, 옆면 사슬). J1·J5·J6은 0°로 두고 J2·J3·J4로 화면 가운데 위치와 기울기를 맞춘다(D06-3).

좌표는 모델 좌표(m): +Y 화면 쪽, 사용자는 −Y, +Z 위, 책상 윗면 Z = 0.0055 m. 관절 원점은 models/final/monitor_arm_joints.txt,
패널 앞면 가운데는 J6 원점 + (0, −52.9, 0) mm다.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
_J = np.loadtxt(ROOT / "models/final/monitor_arm_joints.txt", skiprows=5, max_rows=6, usecols=range(1, 7)) / 1000.0
PIVOTS = [(_J[k, 1], _J[k, 2]) for k in (1, 2, 3)]            # J2·J3·J4 축 (y, z)
PANEL = (_J[5, 1] - 0.0529, _J[5, 2])                        # 영점 자세의 패널 앞면 가운데 (y, z)


def _rot(p, c, a):
    y, z = p[0] - c[0], p[1] - c[1]
    return (c[0] + y * math.cos(a) - z * math.sin(a), c[1] + y * math.sin(a) + z * math.cos(a))


def panel(q_rad) -> tuple:
    """관절각 6개(rad) → (패널 앞면 가운데 y, z (m), 화면 법선 각(rad, 0이면 −Y를 봄, 양수면 아래로 숙여 봄))."""
    p = PANEL
    for k, c in zip((3, 2, 1), reversed(PIVOTS)):
        p = _rot(p, c, q_rad[k])
    return p[0], p[1], q_rad[1] + q_rad[2] + q_rad[3]


def solve(position, rotation, q0, bounds_deg=None) -> np.ndarray | None:
    """화면 목표 위치(m)와 회전(3×3, 1열이 사람을 향한 화면 법선), 시작 관절각(rad) → 관절각 6개 또는 None.

    위치(y, z)를 먼저 맞추고 기울기는 가중치를 낮춰(0.002 m/rad) 맞추는 가중 최소제곱 뉴턴법이다. 매 걸음 관절을
    bounds_deg(J2·J3·J4 (하한, 상한), 기본은 설정의 운전 범위) 안으로 자른다. 위치를 2 mm 안으로 못 맞추면 None이다.
    """
    from eye_level_arm.config import load_config
    cfg = load_config()
    j = cfg["joint"]
    if bounds_deg is None:
        bounds_deg = ((j["j2_min_deg"], j["j2_max_deg"]), (j["j3_operating_min_deg"], j["j3_operating_max_deg"]),
                      (j["j4_min_deg"], j["j4_max_deg"]))
    lo = np.radians([b[0] for b in bounds_deg]); hi = np.radians([b[1] for b in bounds_deg])
    normal = np.asarray(rotation, float)[:, 1]
    tilt = math.atan2(-normal[2], -normal[1])                   # −Y를 보면 0, 아래(사람 쪽 아래)를 보면 양수(panel의 J2+J3+J4와 같은 부호)
    goal = np.array([position[1], position[2], tilt])
    w = np.array([1.0, 1.0, 0.002])
    q = np.array(q0, float)
    q[1:4] = np.clip(q[1:4], lo, hi)
    for _ in range(100):
        f = (np.array(panel(q)) - goal) * w
        jac = np.zeros((3, 3))
        for i, k in enumerate((1, 2, 3)):
            dq = q.copy(); dq[k] += 1e-6
            jac[:, i] = ((np.array(panel(dq)) - goal) * w - f) / 1e-6
        free = np.ones(3, bool)
        for _pass in range(3):   # 범위 끝에 붙어 밖으로 밀리는 관절은 고정하고 나머지로 다시 푼다
            jf = jac * free
            step = np.linalg.lstsq(jf.T @ jf + 1e-6 * np.eye(3), -jf.T @ f, rcond=None)[0] * free
            out = ((q[1:4] <= lo + 1e-9) & (step < 0)) | ((q[1:4] >= hi - 1e-9) & (step > 0))
            if not out.any():
                break
            free &= ~out
        q[1:4] = np.clip(q[1:4] + np.clip(step, -0.1, 0.1), lo, hi)
        if np.linalg.norm(step) < 1e-7:
            break
    err = np.array(panel(q)) - goal
    return q if math.hypot(err[0], err[1]) < cfg["alignment"]["ik_tol_m"] else None
