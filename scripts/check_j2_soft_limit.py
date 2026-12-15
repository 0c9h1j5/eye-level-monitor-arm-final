"""J1 기둥–위팔 틈 25 mm 미만 구간의 J2 소프트 한계 검증과 다섯 자세 도달성(2026-12-15 안전 대책).

D06-3 "끼임 25 mm": J1 기둥–위팔 틈이 25 mm에 못 미친다(외형 4차 원본은 숙이기 13.1 mm, "그대로" 결정).
이 스크립트는 (1) 기둥(`j1_column`)–위팔(`j2_beam`) 최단 거리가 25 mm 이상인 J2 범위의 경계를 정밀하게 구하고,
(2) 다섯 자세(sit·lean·recline·stand·head_forward)의 확정 관절각이 그 안인지 보고,
(3) J2를 그 범위로 줄인 채 같은 목표(TARGET, R-08 40 mm·R-10 50 mm·겹침 0)에 닿는 해가 있는지 역기구학으로 다시 푼다.
어느 목표든 닿지 못하면 각도 제한을 적용하지 않고(모델·overrides.json·문서의 관절 범위는 그대로) 수치만 보고한다.

기둥–위팔 틈은 J2 각만의 함수다(기둥은 J1과 함께 돌고, 위팔은 J2만 따른다). J3 이후는 영향이 없다.
다른 쌍(`j1_riser`–`j2_beam` 26.9 mm 이상, J1·J2 어깨 반원통끼리는 관절로 이어진 이웃)은 25 mm 아래로 내려가지 않거나 대상이 아니다.

사용: uv run python scripts/check_j2_soft_limit.py [--no-ik] [--seeds=60]
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as cr  # noqa: E402

MIN_GAP_M = 0.025               # 끼임 기준(D06-3, 2026-12-11 결정의 25 mm)
PILLAR, UPPER_ARM = "j1_column", "j2_beam"
J2 = 1                          # qpos 번호


def pillar_gap_m(model, data, q2):
    """J2 각(rad)에서 J1 기둥–위팔 최단 거리(m). 다른 관절은 0(영향 없음)."""
    data.qpos[:] = 0.0
    data.qpos[J2] = q2
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    return mujoco.mj_geomDistance(model, data, model.geom(PILLAR).id, model.geom(UPPER_ARM).id, 0.5, None)


def soft_limit_rad(model, data, min_gap=MIN_GAP_M):
    """|J2|가 이 값 이하이면 기둥–위팔 틈이 min_gap 이상이 되는 가장 큰 각(rad). 0에서 J2 한계까지 이분.

    틈은 0에서 가장 크고 |J2|가 커질수록 줄어든다(0 기준 좌우 대칭, 아래에서 확인한다).
    """
    hi = float(model.jnt_range[J2][1])
    assert pillar_gap_m(model, data, 0.0) >= min_gap and pillar_gap_m(model, data, hi) < min_gap
    lo = 0.0
    for _ in range(80):
        mid = (lo + hi) / 2
        if pillar_gap_m(model, data, mid) >= min_gap:
            lo = mid
        else:
            hi = mid
    return lo


def sweep_monotonic(model, data, limit, step_deg=0.25):
    """0~J2 한계에서 틈이 줄어들기만 하고(단조), 음수 쪽도 같은지 본다. 반환: (단조인가, 좌우 최대 차이 mm)."""
    top = float(model.jnt_range[J2][1])
    qs = np.arange(0.0, top, np.radians(step_deg))
    pos = np.array([pillar_gap_m(model, data, q) for q in qs])
    neg = np.array([pillar_gap_m(model, data, -q) for q in qs])
    return bool(np.all(np.diff(pos) <= 1e-9)), float(np.max(np.abs(pos - neg)) * 1000)


class LimitedReach(cr.Reach):
    """J2를 [-limit, +limit]로 줄인 Reach. 원래 `solve`는 시작점이 이미 목표에 닿아 있으면 범위로 자르기 전에 끝나서
    범위 밖 시작점(확정 자세 q_key 등)을 그대로 돌려준다. 여기서는 시작점을 먼저 범위로 자르고, 돌려주는 해도 범위 안인지 확인한다."""

    def __init__(self, model_path, limit):
        super().__init__(model_path)
        self.lim[J2] = (-limit, limit)

    def solve(self, q0, target, Rt, iters=300, lam=0.05):
        q, ep, ang = super().solve(np.clip(q0, self.lim[:, 0], self.lim[:, 1]), target, Rt, iters, lam)
        assert np.all(q >= self.lim[:, 0] - 1e-12) and np.all(q <= self.lim[:, 1] + 1e-12)
        return q, ep, ang

    def solve_clear(self, q0, target, Rt, iters=120, lam=0.02, extra=0.001):
        """간격 벌점 풀이도 같다: 시작점이 이미 좋으면 한 걸음도 안 가서 범위 밖 시작점을 그대로 돌려주므로 먼저 자른다."""
        q = super().solve_clear(np.clip(q0, self.lim[:, 0], self.lim[:, 1]), target, Rt, iters, lam, extra)
        assert np.all(q >= self.lim[:, 0] - 1e-12) and np.all(q <= self.lim[:, 1] + 1e-12)
        return q


def reach_with_j2_limit(limit, seeds=60, keys=cr.KEYS):
    """J2를 [-limit, +limit]로 줄여 다섯 목표를 다시 푼다(시작점 seeds개). 반환: {자세: check() 결과}."""
    r = LimitedReach(str(cr.ROOT / "models/monitor_arm_v4.xml"), limit)
    return {k: r.check(k, seeds=seeds) for k in keys}


def main(argv):
    r = cr.Reach(str(cr.ROOT / "models/monitor_arm_v4.xml"))
    m, d = r.m, r.d
    lim = soft_limit_rad(m, d)
    mono, asym = sweep_monotonic(m, d, lim)
    print(f"[1] 기둥({PILLAR})–위팔({UPPER_ARM}) 틈 {MIN_GAP_M * 1000:.0f} mm 경계: |J2| ≤ {np.degrees(lim):.4f}° ({lim:.5f} rad)")
    print(f"    경계에서 틈 {pillar_gap_m(m, d, lim) * 1000:.4f} mm(+), {pillar_gap_m(m, d, -lim) * 1000:.4f} mm(−), "
          f"경계를 0.001° 넘으면 {pillar_gap_m(m, d, lim + np.radians(0.001)) * 1000:.4f} mm")
    print(f"    0~{np.degrees(m.jnt_range[J2][1]):.0f}°에서 틈은 {'줄어들기만 함(단조)' if mono else '단조 아님'}, 좌우 대칭 차이 최대 {asym:.2e} mm")
    print(f"    J2 한계 ±{np.degrees(m.jnt_range[J2][1]):.0f}°에서 틈 {pillar_gap_m(m, d, float(m.jnt_range[J2][1])) * 1000:.1f} mm")
    print("[2] 확정 자세(keyframe)의 J2와 기둥–위팔 틈")
    outside = []
    for k in cr.KEYS:
        q2 = float(m.key_qpos[r.key[k]][J2])
        gap = pillar_gap_m(m, d, q2) * 1000
        inside = abs(q2) <= lim
        if not inside:
            outside.append(k)
        print(f"    {k:<13} J2 {np.degrees(q2):+7.2f}°  틈 {gap:6.2f} mm  {'안' if inside else '밖(소프트 한계 위반)'}")
    if "--no-ik" in argv:
        return {"limit_rad": lim, "outside": outside}
    seeds = next((int(a.split("=")[1]) for a in argv if a.startswith("--seeds=")), 60)
    print(f"[3] J2를 ±{np.degrees(lim):.2f}°로 줄인 채 같은 목표를 다시 풀기(check_reach --ik와 같은 방법, 시작점 {seeds}개)")
    base = {k: r.check(k) for k in cr.KEYS}
    cut = reach_with_j2_limit(lim, seeds)
    unreachable = []
    for k in cr.KEYS:
        b, c = base[k], cut[k]
        reached = c["status"] == "닿음" and abs(float(c["q"][J2])) <= lim + 1e-9
        if not reached:
            unreachable.append(k)
        dmax = c["dist"] - c["short"]
        extra = ""
        if reached:
            q2 = float(c["q"][J2])
            extra = f" J2 {np.degrees(q2):+.2f}° 틈 {pillar_gap_m(m, d, q2) * 1000:.1f} mm"
        print(f"    {k:<13} 제한 없음 {b['status']}(최대 {(b['dist'] - b['short']) * 1000:.0f} mm) → 제한 {c['status']}"
              f"(목표 {c['dist'] * 1000:.0f} mm, 간격 지키는 최대 눈–화면 거리 {dmax * 1000:.0f} mm, 모자란 {c['short'] * 1000:.0f} mm){extra}")
    verdict = "적용 가능" if not unreachable else "적용 불가(도달 못 하는 목표 있음)"
    print(f"[판정] 소프트 한계 |J2| ≤ {np.degrees(lim):.2f}°: {verdict}  밖에 있는 확정 자세 {outside or '없음'}, 도달 못 한 목표 {unreachable or '없음'}")
    return {"limit_rad": lim, "outside": outside, "unreachable": unreachable, "base": base, "cut": cut}


if __name__ == "__main__":
    main(sys.argv[1:])
