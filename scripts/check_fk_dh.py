"""모니터암 v4의 표준 DH 정기구학을 MuJoCo의 monitor_screen_center site와 비교한다(D06-3 "DH 파라미터와 정기구학").

표준 DH: T(i-1→i) = Rz(θ) · Tz(d) · Tx(a) · Rx(α), θ = q + 보정.  q는 MuJoCo 관절각(부호 같음).
{0} = arm_base(월드 z축으로 −90° 회전), {6} 원점 = monitor_screen_center. monitor_screen_center site 자세 = {6} 자세 · TOOL_R.

사용: uv run python scripts/check_fk_dh.py   (오차가 허용값을 넘으면 종료 코드 1)
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MODEL = ROOT / "models/monitor_arm_v4.xml"
SCENE = ROOT / "scenes/desk.xml"          # 5자세 keyframe

# (θ 보정[deg], d[m], a[m], α[deg])
DH = [
    (90, 0.195, 0.0, 90),
    (90, 0.0, 0.385, 0),
    (90, -0.026, 0.0, 90),
    (180, 0.302, 0.0, 90),
    (90, 0.0, 0.0, 90),
    (180, -0.1456, 0.00685, 0),
]
RANGE_DEG = [(-170, 170), (-100, 100), (-150, 150), (-175, 175), (-100, 14.5), (-175, 175)]
BASE_POS = np.array([0.0, 0.174, 0.72])
BASE_R = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
TOOL_R = np.array([[0.0, 0.0, -1.0],        # {6}에서 본 monitor_screen_center site 축(열 = site x, y, z)
                   [-1.0, 0.0, 0.0],
                   [0.0, 1.0, 0.0]])
POS_TOL = 1e-9   # m
ROT_TOL = 1e-9   # rad


def dh_matrix(theta, d, a, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk(q):
    """관절각 q(6개, rad) → 월드에서 본 monitor_screen_center의 4×4 자세."""
    T = np.eye(4)
    T[:3, :3] = BASE_R
    T[:3, 3] = BASE_POS
    for qi, (offset, d, a, alpha) in zip(q, DH):
        T = T @ dh_matrix(qi + np.radians(offset), d, a, np.radians(alpha))
    T[:3, :3] = T[:3, :3] @ TOOL_R
    return T


def _error(m, d):
    mujoco.mj_forward(m, d)
    sid = m.site("monitor_screen_center").id
    T = fk(d.qpos[:6])
    R = d.site_xmat[sid].reshape(3, 3)
    pos = np.linalg.norm(T[:3, 3] - d.site_xpos[sid])
    # 두 회전 사이 각. arccos(trace)는 0 근처에서 정밀도가 1e-8이라 현의 길이로 계산한다
    rot = 2 * np.arcsin(min(1.0, np.linalg.norm(T[:3, :3] - R) / (2 * np.sqrt(2))))
    return float(pos), float(rot)


def keyframe_errors():
    """장면 keyframe마다 (위치 오차 m, 방향 오차 rad)."""
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    d = mujoco.MjData(m)
    out = {}
    for i in range(m.nkey):
        mujoco.mj_resetDataKeyframe(m, d, i)
        out[m.key(i).name] = _error(m, d)
    return out


def random_errors(n=500, seed=0):
    """관절 범위 안 무작위 각도 n개의 최대 (위치 오차, 방향 오차)."""
    m = mujoco.MjModel.from_xml_path(str(MODEL))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    errs = []
    for _ in range(n):
        d.qpos[:6] = rng.uniform(m.jnt_range[:6, 0], m.jnt_range[:6, 1])
        errs.append(_error(m, d))
    return tuple(np.max(errs, axis=0))


def main():
    rows = keyframe_errors()
    rows["무작위 500"] = random_errors()
    print(f"허용 오차: 위치 {POS_TOL:g} m, 방향 {ROT_TOL:g} rad")
    ok = True
    for name, (pos, rot) in rows.items():
        passed = pos < POS_TOL and rot < ROT_TOL
        ok &= passed
        print(f"{name:<13} 위치 {pos:.2e} m  방향 {rot:.2e} rad  {'통과' if passed else '실패'}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
