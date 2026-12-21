"""J1 기둥–위팔 틈 25 mm의 J2 소프트 한계(|J2| ≤ 59.49°) 검증과 적용 판단(2026-12-15).

D06-3 "끼임 25 mm": J1 기둥–위팔 틈이 25 mm에 못 미친다(외형 4차 원본은 숙이기 13.1 mm, "그대로" 결정).
(1) 기둥(`j1_column`)–위팔(`j2_beam`) 최단 거리가 25 mm 이상인 J2 범위의 경계를 정밀하게 구하고,
(2) 다섯 자세의 확정 J2가 그 안인지 보고(숙이기 R-13·고개 내밀기 R-06은 화면을 유지하는 경고 자세라 이동 목표가 아니므로 **참고점**으로만 표시),
(3) 실제 이동 경로(앉기·기대기·서기 자세 사이, 기대기 → 후퇴 2.0 s → 후퇴 → 목표 4.0 s, 전원을 켠 뒤 장착 위치(sit) 가는 길)의 최대 |J2|와 틈을 구하고,
(4) J2를 그 범위로 줄여도 이동 목표(sit·recline·stand)가 같은 조건(R-08 40 mm·R-10 50 mm·겹침 0)으로 닿는지 역기구학으로 다시 푼다.
이동 경로가 하나라도 밖이거나 이동 목표가 닿지 못하면 제한을 적용하지 않는다. 모두 안이면 `overrides.json:j2_soft_limit`에 적은 값(`check_reach.J2_SOFT_LIMIT_RAD`)으로 적용한다.

검증 수준(한계): 기둥–위팔 틈은 J2 각만의 함수라(기둥은 J1과 함께 돌고 위팔은 J2만 따른다) 경계는 이 저장소 MuJoCo 충돌 geom(원기둥·상자 단순 형상)의 최단 거리다.
외형 STL 메시 사이의 간섭·여유는 계산하지 않았다(메시는 `contype=0` 시각용). 경로는 계획한 꺾은선(관절 공간 선형 보간)이라 J2가 구간마다 선형이고 최댓값은 꼭짓점에서 정확히 나온다
(시간 계획이 단조인 minimum jerk라 되돌림·넘침이 없다). 틈은 경로를 4001점으로 표본해 보태 확인한다. 추종 오차·가스 스프링·정지 시 처짐·백래시·제조 공차·실물 메시는 넣지 않았다.
다른 쌍(`j1_riser`–`j2_beam` 26.9 mm 이상, J1·J2 어깨 반원통끼리는 관절로 이어진 이웃)은 25 mm 아래로 내려가지 않거나 대상이 아니다. J3 이후는 영향이 없다.

사용: uv run python scripts/check_j2_soft_limit.py [--no-ik] [--seeds=60]
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as cr  # noqa: E402
import recline_leave as leave  # noqa: E402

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

    def check(self, key, dist=None, seeds=60):
        return self._check(key, dist, seeds)       # 이 클래스는 자기 limit으로 줄인다(check_reach.check의 기본 소프트 한계를 쓰지 않음)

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


REAL_POSES = tuple(k for k in cr.KEYS if k not in cr.REFERENCE_KEYS)      # 이동 목표: sit·recline·stand
OVERRIDES = json.loads((cr.ROOT / "models/exterior_v4/overrides.json").read_text(encoding="utf8"))
VIA = OVERRIDES["transition_via_rad"]


def key_q(m, r):
    q = {k: m.key_qpos[r.key[k]][:6].copy() for k in cr.KEYS}
    q["retreat"], q["power_on"] = leave.Q.copy(), np.zeros(6)       # 후퇴 자세, 전원을 켠 뒤 장착 위치(sit)로 가기 시작하는 자세(모델 0점)
    return q


def route(q, a, b):
    """a→b의 꺾은선(관절각 점들). `scripts/check_paths.py`와 같은 규칙: 반대 방향은 경유를 거꾸로, 기대기 출발은 후퇴 다리."""
    if a == "recline" and b == "retreat":
        return [q["recline"], q["retreat"]]
    if a == "retreat":
        return [q["retreat"], q[b]]
    if a == "power_on":
        return [q[a], *map(np.array, VIA["zero>sit"]), q[b]]
    if f"{a}>{b}" in VIA:
        return [q[a], *map(np.array, VIA[f"{a}>{b}"]), q[b]]
    return [q[a], *map(np.array, VIA[f"{b}>{a}"][::-1]), q[b]]


def path_list():
    """(출발, 도착, 이동 구분). 이동 구분: 'real' = 실제 이동, 'reference' = 숙이기·고개 내밀기가 끼는 길(참고, 화면을 옮기지 않아 실제로는 안 쓰는 길)."""
    P = list(cr.KEYS)
    legs = [(a, b) for a in P for b in P if a != b and a != "recline"]          # 기대기 출발은 승인 순서(후퇴 다리)만 쓴다
    legs += [("recline", "retreat")] + [("retreat", b) for b in leave.TO] + [("power_on", "sit")]
    ref = set(cr.REFERENCE_KEYS)
    return [(a, b, "reference" if {a, b} & ref else "real") for a, b in legs]


def audit_paths(r, limit, n=4001):
    """모든 이동 경로의 최대 |J2|(꼭짓점, 정확)·4001점 표본의 기둥–위팔 최소 틈. 반환: [{from,to,kind,max_deg,at,min_gap_mm,inside}]."""
    m, d = r.m, r.d
    q = key_q(m, r)
    out = []
    for a, b, kind in path_list():
        pts = route(q, a, b)
        j2 = np.array([p[J2] for p in pts])
        # 표본: 꺾은선 길이(구간 최대 관절 이동량)에 비례한 진행률로 4001점
        seg = np.array([np.abs(y - x).max() for x, y in zip(pts, pts[1:])])
        edge = np.concatenate([[0.0], np.cumsum(seg) / seg.sum()])
        S = np.linspace(0, 1, n)
        j2s = np.empty(n)
        for k, s in enumerate(S):
            i = min(int(np.searchsorted(edge, s, side="right")) - 1, len(seg) - 1)
            j2s[k] = pts[i][J2] + (pts[i + 1][J2] - pts[i][J2]) * (s - edge[i]) / (edge[i + 1] - edge[i])
        gap = min(pillar_gap_m(m, d, x) for x in j2s) * 1000
        imax = int(np.argmax(np.abs(j2)))
        out.append({"from": a, "to": b, "kind": kind, "max_rad": float(abs(j2[imax])), "max_deg": float(np.degrees(abs(j2[imax]))),
                    "sample_max_deg": float(np.degrees(np.abs(j2s).max())), "min_gap_mm": float(gap),
                    "inside": bool(np.abs(j2).max() <= limit), "j2_deg_points": [round(float(np.degrees(x)), 2) for x in j2]})
    return out


def main(argv):
    r = cr.Reach(str(cr.ROOT / "models/monitor_arm_v4.xml"))
    m, d = r.m, r.d
    lim = soft_limit_rad(m, d)
    applied = cr.J2_SOFT_LIMIT_RAD
    assert applied <= lim and lim - applied < np.radians(0.01), "overrides.json:j2_soft_limit.rad는 경계를 소수 넷째 자리 내림한 값이어야 한다"
    mono, asym = sweep_monotonic(m, d, lim)
    print(f"[1] 기둥({PILLAR})–위팔({UPPER_ARM}) 틈 {MIN_GAP_M * 1000:.0f} mm 경계: |J2| ≤ {np.degrees(lim):.4f}° ({lim:.5f} rad), 적용값 {np.degrees(applied):.4f}° ({applied} rad)")
    print(f"    경계에서 틈 {pillar_gap_m(m, d, lim) * 1000:.4f} mm(+), {pillar_gap_m(m, d, -lim) * 1000:.4f} mm(−), "
          f"경계를 0.001° 넘으면 {pillar_gap_m(m, d, lim + np.radians(0.001)) * 1000:.4f} mm, 적용값에서 {pillar_gap_m(m, d, applied) * 1000:.4f} mm")
    print(f"    0~{np.degrees(m.jnt_range[J2][1]):.0f}°에서 틈은 {'줄어들기만 함(단조)' if mono else '단조 아님'}, 좌우 대칭 차이 최대 {asym:.2e} mm")
    print(f"    J2 한계 ±{np.degrees(m.jnt_range[J2][1]):.0f}°에서 틈 {pillar_gap_m(m, d, float(m.jnt_range[J2][1])) * 1000:.1f} mm (모델의 J2 관절 범위는 이 값 그대로 둔다)")
    print("[2] 확정 자세(keyframe)의 J2와 기둥–위팔 틈 (참고점 = 화면을 옮기지 않는 경고 자세, 이동 목표 아님)")
    outside_real, outside_ref = [], []
    for k in cr.KEYS:
        q2 = float(m.key_qpos[r.key[k]][J2])
        gap = pillar_gap_m(m, d, q2) * 1000
        inside = abs(q2) <= applied
        ref = k in cr.REFERENCE_KEYS
        if not inside:
            (outside_ref if ref else outside_real).append(k)
        print(f"    {k:<13} J2 {np.degrees(q2):+7.2f}°  틈 {gap:6.2f} mm  {'안' if inside else '밖'}{'  [참고점]' if ref else ''}")
    print("[3] 이동 경로의 최대 |J2|(꼭짓점, 정확)와 4001점 표본의 최소 틈. 한계 "
          f"{np.degrees(applied):.4f}°")
    paths = audit_paths(r, applied)
    for p in paths:
        print(f"    {p['from']:>12} → {p['to']:<12} [{'실제' if p['kind'] == 'real' else '참고'}] 최대 |J2| {p['max_deg']:7.3f}° (표본 {p['sample_max_deg']:7.3f}°) "
              f"최소 틈 {p['min_gap_mm']:6.2f} mm {'안' if p['inside'] else '밖'}  J2 점 {p['j2_deg_points']}")
    real_out = [f"{p['from']}→{p['to']}" for p in paths if p["kind"] == "real" and not p["inside"]]
    ref_out = [f"{p['from']}→{p['to']}" for p in paths if p["kind"] == "reference" and not p["inside"]]
    if "--no-ik" in argv:
        return {"limit_rad": lim, "applied_rad": applied, "paths": paths, "outside_real": outside_real, "real_paths_out": real_out}
    seeds = next((int(a.split("=")[1]) for a in argv if a.startswith("--seeds=")), 60)
    print(f"[4] J2를 ±{np.degrees(applied):.2f}°로 줄인 채 같은 목표를 다시 풀기(check_reach --ik와 같은 방법, 시작점 {seeds}개)")
    base = {k: r._check(k) for k in cr.KEYS}                     # 제한 없음(모델 J2 ±100°)
    cut = reach_with_j2_limit(applied, seeds)
    unreachable = []
    for k in cr.KEYS:
        b, c = base[k], cut[k]
        ref = k in cr.REFERENCE_KEYS
        reached = c["status"] == "닿음" and abs(float(c["q"][J2])) <= applied + 1e-9
        if not reached and not ref:
            unreachable.append(k)
        dmax = c["dist"] - c["short"]
        extra = ""
        if reached:
            q2 = float(c["q"][J2])
            extra = f" J2 {np.degrees(q2):+.2f}° 틈 {pillar_gap_m(m, d, q2) * 1000:.1f} mm"
        print(f"    {k:<13}{'[참고점]' if ref else '        '} 제한 없음 {b['status']}(최대 {(b['dist'] - b['short']) * 1000:.0f} mm) → 제한 {c['status']}"
              f"(목표 {c['dist'] * 1000:.0f} mm, 간격 지키는 최대 눈–화면 거리 {dmax * 1000:.0f} mm, 모자란 {c['short'] * 1000:.0f} mm){extra}")
    ok = not (outside_real or real_out or unreachable)
    print(f"[판정] 소프트 한계 |J2| ≤ {np.degrees(applied):.2f}°: {'적용' if ok else '미적용'}  "
          f"밖의 이동 자세 {outside_real or '없음'}, 밖의 실제 이동 경로 {real_out or '없음'}, 도달 못 한 이동 목표 {unreachable or '없음'}  "
          f"(참고점 밖 {outside_ref or '없음'}, 참고 경로 밖 {len(ref_out)}개)")
    return {"limit_rad": lim, "applied_rad": applied, "outside_real": outside_real, "outside_ref": outside_ref, "real_paths_out": real_out,
            "unreachable": unreachable, "paths": paths, "base": base, "cut": cut, "applied": ok}


if __name__ == "__main__":
    main(sys.argv[1:])
