"""230경로 밖 시작 자세의 정전 복귀 시간(재현 규칙, 시간만). 작성 최현준.

재현 규칙: 시작 → J5·J6 0° → 쉬는 자세 직전(J3 − approach_deg) → 받침 접근 → 유지. 속도 10 °/s, 관절별 가속 한도
(check_return_paths와 같음), G-H1 들어 올림 경유점 없음. 시작 격자는 J2 4값 × J3(10° 간격에 운전 하한 −85°, 53°,
운전 상한 +56.6° 경계를 더함) × J4 5값 × J5·J6 3값이고 충돌 거르기 없이 시간만 본다(거르면 후보가 줄 뿐이라 최장은 같거나
짧다). J3 운전 범위(−85°~+56.6°)와 전 기구 하한(−164.2°~+56.6°)을 비교한다. D08의 "4,141개"는 이 스크립트 이전에
충돌을 거른 별도 격자의 표본 수이고, 이 스크립트의 표본 수는 실행 출력에 나온다.

실행: uv run python scripts/check_return_sweep.py
"""
import itertools
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]
import check_return_paths as crp  # noqa: E402

P, J = crp.POWER, crp.JOINT
REST = np.array([crp.REST[f"j{k}_deg"] for k in range(1, 7)], float)


def seg(a, b, approach=False):
    speed = np.ones(6) * (P["approach_deg_s"] if approach else P["return_deg_s"])
    accel = np.ones(6) * P["approach_accel_deg_s2"] if approach else np.minimum(np.asarray(J["cmd_accel_deg_s2"], float), 2 * speed)
    return crp.segment_time(b - a, speed, accel)[0]


def rule_time(q0):
    q0 = np.asarray(q0, float)
    align = q0.copy(); align[4:] = 0
    pad = align.copy(); pad[1:4] = REST[1:4]
    stag = pad.copy(); stag[P["approach_joint"] - 1] -= P["approach_deg"]
    return seg(q0, align) + seg(align, stag) + seg(stag, pad, True) + P["pad_hold_s"]


def grid(j3_min):
    # 10° 간격 격자에 운전 하한(−85°)·운전 상한(+56.6°) 경계를 넣는다. 상한 밖(+56.6~+58.5°)은 운전에서 쓰지 않는다
    top = J["j3_operating_max_deg"]
    j3s = np.unique(np.r_[np.arange(J["j3_min_deg"], top, 10.0), top, 53.0, J["j3_operating_min_deg"]])
    for j2, j3, j4, j5, j6 in itertools.product((-35, -20, 0, 20), j3s, (-43, -20, 0, 20, 48), (-93, 0, 93), (-92, 0, 92)):
        if j3 >= j3_min - 1e-9:
            yield [0.0, j2, float(j3), j4, j5, j6]


def routes_under_current_rules(previous=False):
    """230경로의 출발 자세 가운데 지금 운전 규칙(여섯 축 규칙)을 지키는 것과 그 최장 시간."""
    from eye_level_arm.safety.safety import normal_goal, six_axis_ok
    idx = crp.valid_routes()
    keep = []
    for i in idx:
        route = crp.ROUTES["routes"][i]
        start = crp.waypoints(route)[0]
        if normal_goal(start, returning=previous) and six_axis_ok(start):
            keep.append((crp.timing(route)[0], int(i)))
    return len(idx), keep


def main():
    n, before = routes_under_current_rules(previous=True)
    print(f"이전 운전 규칙 안 {len(before)}개 최장 {max(before)[0]:.2f} s")
    n, keep = routes_under_current_rules()
    print(f"운전 범위 밖 출발 {n-len(keep)}개 포함 전체 {n}개 최장 "
          f"{max(crp.timing(crp.ROUTES['routes'][i])[0] for i in crp.valid_routes()):.2f} s")
    t, i = max(keep)
    print(f"230경로 중 새 운전 규칙 안 {len(keep)}개(밖 {n - len(keep)}개), 그 가운데 최장 {t:.2f} s(경로 {i})")
    for name, lo in (("전 기구 범위", J["j3_min_deg"]), ("J3 운전 범위", J["j3_operating_min_deg"])):
        qs = list(grid(lo))
        t, q = max((rule_time(q), q) for q in qs)
        print(f"{name}(J3 ≥ {lo}°, 격자 {len(qs)}개): 최장 {t:.2f} s, 시작 {np.round(q, 1).tolist()}")


if __name__ == "__main__":
    main()
