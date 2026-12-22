"""150 ms 정지에서 J2~J4 필요 토크 × 1.35가 전류 한도의 몇 %인지 모든 도달 상태를 훑어 찾는다(D06-4 정지 감속).

check_stop_decel.py가 다시 계산하는 "가장 나쁜 상태"는 이 탐색이 찾은 후보다. 탐색은 차분 진화(scipy)로
관절각 J2~J6과 관절 속도 J1~J6 방향을 함께 바꾸며, 각 관절 속도의 크기는
min(명령 속도 상한 × 축별 비율, 한도 가속으로 관절 끝에서 멈출 수 있는 속도)다. J3가 +41.1°보다 크면
큰 접힘 연동의 J4 상한을 지킨다. 찾은 값은 탐색으로 얻은 가장 나쁜 점이고, 전역 최악이라는 증명은 아니다
(씨앗 여러 개로 다시 돌려 같은 값이 나오는지 본다).

실행: uv run --group analysis python scripts/search_stop_limits.py [--j3-min -85] [--scale 1,1,1,1,1,1]
       uv run --group analysis python scripts/search_stop_limits.py --report   # D06-4 표의 값들
       uv run --group analysis python scripts/search_stop_limits.py --move     # 5 s 이동 요구 토크(운전 범위)
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src"))
import check_stop_decel as cs  # noqa: E402
from eye_level_arm.safety.safety import j4_interlock_max_deg  # noqa: E402

CFG = cs.CFG
DECEL = CFG["safety"]["stop_decel_s"]
J = CFG["joint"]
LO = np.array([-J["j1_limit_deg"], J["j2_min_deg"], J["j3_min_deg"], J["j4_min_deg"], -J["j5_limit_deg"], -J["j6_limit_deg"]], float)
HI = np.array([J["j1_limit_deg"], J["j2_max_deg"], J["j3_operating_max_deg"], J["j4_max_deg"], J["j5_limit_deg"], J["j6_limit_deg"]], float)
J3_FOLD = CFG["interlock"]["j3_above_deg"]
TARGET = 0.95
SEEDS = (7, 11, 23)


def velocity(q, direction, scale):
    """관절각(°), 방향(−1~1), 축별 비율 → 관절 속도(rad/s)"""
    reach = np.sqrt(2 * cs.ACC * np.radians(np.maximum(np.minimum(q - LO, HI - q), 0)))
    return np.clip(direction, -1, 1) * np.minimum(cs.SPEED * np.asarray(scale, float), reach)


def ratio(q, v, joint, decel=DECEL):
    """J2~J4(joint 0~2) 필요 토크 × 1.35 ÷ 전류 한도"""
    r = cs.rne(q, v, -v / decel)
    return abs(r[7 + joint]) * cs.FACTOR / cs.LIMIT[joint]


def worst(joint, j3_lo, j3_hi, scale=(1,) * 6, static=False, seed=7, decel=DECEL):
    """관절 joint의 가장 나쁜 비율과 그 상태(관절각 °, 속도 °/s)"""
    def f(x):
        q = np.r_[0.0, x[:5]]
        if q[2] > J3_FOLD and q[3] > j4_interlock_max_deg(q[1]):
            return 10.0
        v = np.zeros(6) if static else velocity(q, x[5:], scale)
        return -ratio(q, v, joint, decel)
    bounds = [(LO[1], HI[1]), (j3_lo, j3_hi), (LO[3], HI[3]), (LO[4], HI[4]), (LO[5], HI[5])] + [(-1, 1)] * 6
    res = differential_evolution(f, bounds, seed=seed, tol=1e-7, maxiter=300, polish=True)
    q = np.r_[0.0, res.x[:5]]
    v = np.zeros(6) if static else velocity(q, res.x[5:], scale)
    return -res.fun, q, np.degrees(v)


def worst_all(joint, j3_lo, j3_hi, scale=(1,) * 6, static=False):
    return max(worst(joint, j3_lo, j3_hi, scale, static, s)[0] for s in SEEDS)


def largest_scale(joint, j3_lo, j3_hi, axes, target=TARGET, iters=9):
    """axes에 든 관절의 속도 비율을 같이 줄여 joint가 target 안에 드는 가장 큰 비율(이진 탐색)"""
    def sc(k):
        s = np.ones(6)
        s[list(axes)] = k
        return s
    if worst_all(joint, j3_lo, j3_hi, sc(1.0)) <= target:
        return 1.0
    lo, hi = 0.0, 1.0
    for _ in range(iters):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if worst_all(joint, j3_lo, j3_hi, sc(mid)) <= target else (lo, mid)
    return lo


def report():
    full_lo, top = LO[2], HI[2]
    print("[1] 축별 가장 나쁜 비율(150 ms, × 1.35, 전류 한도 대비), 지금 속도")
    for lo in (full_lo, -100.0, -85.0):
        print(f"  J3 ≥ {lo:7.1f}°  J2 {worst_all(0, lo, top):.3f}  J3 {worst_all(1, lo, top):.3f}  J4 {worst_all(2, lo, top):.3f}"
              f"  | 중력만 J2 {worst_all(0, lo, top, static=True):.3f}")
    print("[2] J2가 지금 속도로 95 % 안에 드는 J3 경계")
    a, b = -100.0, -60.0
    for _ in range(9):
        m = (a + b) / 2
        a, b = (a, m) if worst_all(0, m, top) <= TARGET else (m, b)
    print(f"  J3 ≥ {b:.1f}°")
    print("[3] J4가 95 % 안에 드는 가장 큰 속도 비율(J3 ≥ −85°)")
    for name, axes in (("모든 관절", range(6)), ("J2·J3·J4", (1, 2, 3)), ("J3만", (2,)), ("J2만", (1,)), ("J4만", (3,)), ("J2·J3", (1, 2))):
        print(f"  {name:8s} {largest_scale(2, -85.0, top, axes):.3f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--j3-min", type=float, default=LO[2])
    ap.add_argument("--scale", default="1,1,1,1,1,1")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--move", action="store_true", help="5 s 이동 요구 토크(J3 전 범위와 운전 범위)")
    ap.add_argument("--quick", action="store_true", help="--move를 J2 하나, 운전 범위, 씨앗 하나로(실행 시험용)")
    a = ap.parse_args()
    if a.report:
        report()
        return
    if a.move:
        ranges = (CFG["joint"]["j3_operating_min_deg"],) if a.quick else (LO[2], CFG["joint"]["j3_operating_min_deg"])
        for lo in ranges:
            r = move_requirement(lo, seeds=(7,), joints=(0,)) if a.quick else move_requirement(lo)
            print(f"J3 ≥ {lo:7.1f}°  J2~J4 요구 {np.round(r, 2)} N·m, 전류 한도 대비 여유 {np.round((cs.LIMIT[:len(r)] - r) / cs.LIMIT[:len(r)] * 100, 1)} %")
        return
    scale = [float(x) for x in a.scale.split(",")]
    for k in range(3):
        r, q, v = max((worst(k, a.j3_min, HI[2], scale, seed=s) for s in SEEDS), key=lambda t: t[0])
        print(f"J{k + 2} {r:.3f}  q {np.round(q, 1)}  v {np.round(v, 1)}")



def move_requirement(j3_lo, j3_hi=HI[2], seeds=SEEDS, joints=(0, 1, 2)):
    """5 s 이동 요구 토크(D06-4 표): 1.35 × (|중력| + 질량행렬 행 × 가속 상한 + 속도 부호 32종의 속도항 최대). J1·J5·J6 0°."""
    import itertools
    import mujoco
    from eye_level_arm.io.sim import StopTorqueModel
    model = StopTorqueModel()
    m, d = model._m, model._d
    signs = np.array([[1, *s] for s in itertools.product([-1, 1], repeat=5)], float)

    def req(x, joint):
        q = np.radians([0.0, *x, 0.0, 0.0])
        g = model.torque(q, np.zeros(6), np.zeros(6))
        mujoco.mj_crb(m, d); M = np.zeros((6, 6)); mujoco.mj_fullM(m, d, M)
        dyn = np.abs(M[1:4]) @ cs.ACC
        c = max(np.abs(model.torque(q, s * cs.SPEED, np.zeros(6))[1:4] - g[1:4])[joint] for s in signs)
        return cs.FACTOR * (abs(g[1 + joint]) + dyn[joint] + c)

    out = []
    for joint in joints:
        best = max(-differential_evolution(lambda x: -req(x, joint), [(LO[1], HI[1]), (j3_lo, j3_hi), (LO[3], HI[3])],
                                           seed=s, tol=1e-8, polish=True).fun for s in seeds)
        out.append(best)
    return np.array(out)


if __name__ == "__main__":
    main()
