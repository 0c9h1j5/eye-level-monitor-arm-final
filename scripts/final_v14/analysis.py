"""v14 MuJoCo demo numbers: posture targets (R-01 first, then R-02), collision sweep, 5 s move, power-loss return.
Usage: python analysis.py <repo_dir> <raw_mesh_dir> <out_json>"""
import itertools, json, math, sys, tomllib
from pathlib import Path
import numpy as np
import mujoco
sys.path.insert(0, str(Path(__file__).parent))
from kin import JOINTS, REST, WORK, fk, screen_state, in_limits, DESK_Z, CLAMP_INNER_Y, CLAMP_OUTER_Y, PANEL_FRONT, J6_ORIGIN
from collide import Checker

REPO, MESH, OUT = (Path(a) for a in (sys.argv[1:4] if len(sys.argv) > 3 else ("repo", "raw_meshes", "results_v14.json")))
CFG = tomllib.loads((REPO / "config/arm.toml").read_text(encoding="utf-8"))
AL, MOT = CFG["alignment"], CFG["motion"]
DESK_TOP, DESK_BACK = 0.72, 0.35                      # scenes/desk.xml
VMAX = np.array([36, 22, 32, 16, 36, 36.0]); AMAX = np.array([14.4, 8.8, 12.8, 6.4, 14.4, 14.4])  # final_spec 5절
GAZE = {"sit": 0.0, "stand": 0.0, "recline": 32.0}
TILT_TOL, STEP = 10.0, 0.5


def scene_offset(clamp_y):  # model mm -> scene m
    return np.array([0.0, DESK_BACK - clamp_y / 1000, DESK_TOP - DESK_Z / 1000])


def eyes_from_scene():
    m = mujoco.MjModel.from_xml_path(str(REPO / "scenes/desk.xml")); d = mujoco.MjData(m)
    out = {}
    for k in range(m.nkey):
        mujoco.mj_resetDataKeyframe(m, d, k); mujoco.mj_forward(m, d)
        out[m.key(k).name] = dict(eye=d.site_xpos[m.site("user_eye").id].tolist(),
                                  mpos=m.key_mpos[k].reshape(-1, 3).tolist(), mquat=m.key_mquat[k].reshape(-1, 4).tolist())
    return out


def grid():
    r = lambda lo, hi: np.unique(np.append(np.arange(lo, hi + 1e-9, STEP), hi))
    return r(-35, 20), r(-164.2, 58.5), r(-43, 48)


def planar_candidates(eye_mm, gaze_deg, ref):
    """All (J2,J3,J4) on the grid with J1=J5=J6=0 meeting R-01 and tilt; returns arrays incl. R-02 error (mm)."""
    off = ref[1] - (-235.0), ref[2] - 539.0  # J4 -> screen ref (y,z) at zero pose
    g2, g3, g4 = grid(); rows = []
    g = math.radians(gaze_deg); gd = np.array([math.cos(g), math.sin(g)])  # gaze dir in (y_toward_screen=+y, z)
    for q2 in g2:
        Q3, Q4 = np.meshgrid(g3, g4, indexing="ij"); Q3, Q4 = Q3.ravel(), Q4.ravel()
        a2 = math.radians(q2); a3 = np.radians(q2 + Q3); a4 = np.radians(q2 + Q3 + Q4)
        y = -365 * math.sin(a2) + (-235) * np.cos(a3) + off[0] * np.cos(a4) - off[1] * np.sin(a4)
        z = 174 + 365 * math.cos(a2) + (-235) * np.sin(a3) + off[0] * np.sin(a4) + off[1] * np.cos(a4)
        tilt = q2 + Q3 + Q4
        dy, dz = y - eye_mm[1], z - eye_mm[2]
        dist = np.hypot(dy, dz)
        along = dy * gd[0] + dz * gd[1]
        err = np.hypot(dy - along * gd[0], dz - along * gd[1])
        ok = (np.abs(tilt - gaze_deg) <= TILT_TOL) & (dist >= AL["min_m"] * 1000) & (dist <= AL["max_m"] * 1000)
        if ok.any():
            rows.append(np.c_[np.full(ok.sum(), q2), Q3[ok], Q4[ok], err[ok], dist[ok], tilt[ok]])
    return np.vstack(rows) if rows else np.zeros((0, 6))


def measure(q, eye_scene, off, gaze_deg, ref=PANEL_FRONT):
    p, n, up = screen_state(q, ref)
    ps = p / 1000 + off; e = np.asarray(eye_scene)
    v = ps - e; dist = float(np.linalg.norm(v))
    g = math.radians(gaze_deg); gd = np.array([0, math.cos(g), math.sin(g)])
    err = float(np.linalg.norm(v - (v @ gd) * gd))
    tilt = q[1] + q[2] + q[3]
    return dict(screen_center_scene_m=np.round(ps, 4).tolist(), eye_scene_m=np.round(e, 4).tolist(),
                eye_screen_distance_m=round(dist, 4), height_error_mm=round(err * 1000, 1), screen_tilt_deg=round(tilt, 2),
                r01_pass=bool(AL["min_m"] <= dist <= AL["max_m"]), r02_pass=bool(err * 1000 <= AL["error_mm"]))


def solve_pose(name, eye_scene, clamp_y, chk, ref=PANEL_FRONT, check=True):
    off = scene_offset(clamp_y)
    eye_mm = (np.asarray(eye_scene) - off) * 1000
    gaze = GAZE[name]
    c = planar_candidates(eye_mm, gaze, ref)
    if not len(c):
        return dict(found=False)
    target_d = CFG["distance"][f"{name}_m"] * 1000
    order = np.lexsort((np.abs(c[:, 5] - gaze), np.abs(c[:, 4] - target_d), np.round(c[:, 3], 1)))
    best_any = c[order[0]]
    res = dict(found=True, candidates=int(len(c)), best_error_ignoring_collision_mm=round(float(best_any[3]), 1))
    tried = 0
    for i in order if check else order[:1]:
        q = [0.0, float(c[i, 0]), float(c[i, 1]), float(c[i, 2]), 0.0, 0.0]
        tried += 1
        if check:
            col = chk.check(q)
            if col["self_hits"] or col["desk_hits"]:
                continue
        res.update(q_deg=q, collision_checked_candidates=tried, **measure(q, eye_scene, off, gaze, ref))
        return res
    res["note"] = "no collision-free candidate"
    return res


def tri_profile(s):  # triangle velocity profile, normalized
    s = np.clip(s, 0, 1)
    return np.where(s < 0.5, 2 * s * s, 1 - 2 * (1 - s) ** 2)


def trap(t, T, d, vmax):
    """Position fraction for a move of size d (deg) over T s; trapezoid with peak <= vmax if possible."""
    if d < 1e-9:
        return np.zeros_like(t)
    ta = T - d / vmax if 2 * d / T > vmax else T / 2
    a = d / (ta * (T - ta)); v = a * ta
    x = np.where(t < ta, 0.5 * a * t ** 2, np.where(t < T - ta, 0.5 * a * ta ** 2 + v * (t - ta), d - 0.5 * a * (T - t) ** 2))
    return np.clip(x / d, 0, 1)


def limited_time(delta, speed, accel):
    """Joint-space straight segment: minimum time T and ramp ta so every joint stays within speed and accel."""
    d = np.abs(np.asarray(delta, float)); A = float(np.max(d / speed)); B = float(np.max(d / accel))
    if A <= 0:
        return 0.0, 0.0
    return (2 * math.sqrt(B), math.sqrt(B)) if math.sqrt(B) >= A else (A + B / A, B / A)


def ramp_fraction(t, T, ta):
    """Normalized progress for a trapezoid (or triangle) with total T and ramp ta."""
    if T <= 0:
        return np.ones_like(t)
    u = T - ta
    x = np.where(t < ta, t ** 2 / (2 * ta * u), np.where(t < T - ta, ta / (2 * u) + (t - ta) / u, 1 - (T - t) ** 2 / (2 * ta * u)))
    return np.clip(x, 0, 1)


def main():
    chk = Checker(MESH, desk_back_y=CLAMP_INNER_Y)
    chk_outer = Checker(MESH, desk_back_y=CLAMP_OUTER_Y)
    scene = eyes_from_scene()
    R = dict(model="MonitorArm_G_form_joints_v14 (STEP, unchanged)", frames=dict(
        model="mm, +z up, screen faces -y (user side), desk top z=5.5",
        scene="m, scenes/desk.xml frame: desk top 0.72, desk back edge y=+0.35, user at -y",
        install="desk back edge touches clamp inner face (y_model 134.017) unless noted"),
        config=dict(alignment=AL, distance=CFG["distance"], motion=MOT, rest=CFG["rest"]))
    # --- reach table, 4 combos like D06-3, no collision (cross-check) + collision-checked main poses
    tbl = {}
    for ref_name, ref in (("J6_origin", J6_ORIGIN), ("panel_front", PANEL_FRONT)):
        for face, cy, ck in (("clamp_outer_145", CLAMP_OUTER_Y, chk_outer), ("clamp_inner_134", CLAMP_INNER_Y, chk)):
            row = {}
            for nm in ("sit", "stand", "recline"):
                r = solve_pose(nm, scene[nm]["eye"], cy, ck, ref, check=False)
                row[nm] = r.get("best_error_ignoring_collision_mm") if r["found"] else None
            tbl[f"{ref_name}/{face}"] = row
    R["reach_table_no_collision_mm"] = tbl
    poses = {}
    for face, cy, ck in (("clamp_inner_134", CLAMP_INNER_Y, chk), ("clamp_outer_145", CLAMP_OUTER_Y, chk_outer)):
        P = {}
        for nm in ("sit", "recline", "stand"):
            P[nm] = solve_pose(nm, scene[nm]["eye"], cy, ck)
            P[nm]["collision"] = ck.check(P[nm]["q_deg"], True) if "q_deg" in P[nm] else None
        off = scene_offset(cy)
        for nm, follows in (("lean", "sit"), ("head_forward", "sit")):
            q = P[follows]["q_deg"]
            P[nm] = dict(q_deg=q, note=f"경고 자세: 화면은 따라가지 않고 {follows} 자세를 유지(D06-5 S1)",
                         **measure(q, scene[nm]["eye"], off, 0.0), collision=ck.check(q, True))
        P["rest"] = dict(q_deg=REST, note="쉬는 자세(config [rest])", collision=ck.check(REST, True))
        P["work"] = dict(q_deg=WORK, note="Fusion 작업 자세 캡처(J2 10, J3 15, J4 -25)", collision=ck.check(WORK, True))
        poses[face] = P
    R["poses"] = poses
    R["eyes_scene_m"] = {k: np.round(v["eye"], 4).tolist() for k, v in scene.items()}
    # --- 72 limit combos + interlock exploration
    combos = []
    for j2, j3, j4, j5, j6 in itertools.product((-35, 20), (-164.2, 58.5), (-43, 48), (-93, 0, 93), (-92, 0, 92)):
        q = [0, j2, j3, j4, j5, j6]; r = chk.check(q)
        combos.append(dict(q_deg=q, self_hits=[h["pair"] for h in r["self_hits"]], desk_hits=r["desk_hits"]))
    nself = sum(bool(c["self_hits"]) for c in combos); ndesk = sum(bool(c["desk_hits"]) for c in combos)
    inter = {}
    for j2 in (20, 10, 0, -10, -20, -35):
        j4ok = None
        for j4 in np.arange(48, -43.01, -0.5):
            if not chk.check([0, j2, 58.5, float(j4), 0, 0])["self_hits"]:
                j4ok = float(j4); break
        inter[f"J2={j2}"] = dict(max_free_J4_at_J3_58_5_J5_0=j4ok)
    for j2 in (20, -35):
        j5ok = None
        for j5 in np.arange(0, 93.01, 0.5):
            if not chk.check([0, j2, 58.5, 48, float(j5), 0])["self_hits"] and not chk.check([0, j2, 58.5, 48, -float(j5), 0])["self_hits"]:
                j5ok = float(j5); break
        j3ok = None
        for j3 in np.arange(58.5, -164.21, -0.5):
            if not chk.check([0, j2, float(j3), 48, 0, 0])["self_hits"]:
                j3ok = float(j3); break
        inter[f"J2={j2}"].update(min_abs_J5_free_at_J3_58_5_J4_48=j5ok, max_free_J3_at_J4_48_J5_0=j3ok)
    demo = {}
    for j2, j4 in ((20, -4), (-35, 4)):
        q = [0, j2, 58.5, j4, 0, 0]; demo[f"J2={j2},J4={j4}"] = chk.check(q, True)
    R["collision_sweep"] = dict(method="FCL triangle-mesh interference on STEP tessellation (0.1 mm), 7 components = 21 pairs; desk slab 1500x700x30 mm separately",
                                combos=72, self_collisions=nself, desk_collisions=ndesk, results=combos,
                                interlock_scan=inter, interlock_rule_check=demo,
                                rule_doc="J3 큰 구간: J2=+20이면 J4<=-4, J2=-35이면 J4<=+4. J4 +48은 J5≠0 뒤에만. 하강: J4 음수 -> J5·J6 0 -> 하강 (설계안, 미구현)")
    # --- 5 s move sit -> stand (synchronized triangle profile)
    P = poses["clamp_inner_134"]
    qa, qb = np.array(REST, float), np.array(P["sit"]["q_deg"])
    T = MOT["move_s"]; fps = 30; t = np.linspace(0, T, int(T * fps) + 1)
    traj = qa + np.outer(tri_profile(t / T), qb - qa)
    d = np.abs(qb - qa)
    hits = [float(ti) for ti, q in zip(t[::3], traj[::3]) if (lambda r: r["self_hits"] or r["desk_hits"])(chk.check(q.tolist()))]
    off = scene_offset(CLAMP_INNER_Y)
    R["move_5s"] = dict(from_pose="rest", to_pose="sit", duration_s=T, profile="synchronized triangle velocity",
                        delta_deg=np.round(d, 2).tolist(), peak_speed_deg_s=np.round(2 * d / T, 2).tolist(),
                        peak_accel_deg_s2=np.round(4 * d / T ** 2, 2).tolist(), speed_limit_deg_s=VMAX.tolist(), accel_limit_deg_s2=AMAX.tolist(),
                        within_limits=bool(np.all(2 * d / T <= VMAX + 1e-9) and np.all(4 * d / T ** 2 <= AMAX + 1e-9)),
                        collision_samples_with_hits_s=hits,
                        representative_move=dict(delta_deg=[90, 55, 80, 40, 90, 90], peak_speed_deg_s=[36, 22, 32, 16, 36, 36],
                                                 peak_accel_deg_s2=[14.4, 8.8, 12.8, 6.4, 14.4, 14.4], note="삼각 프로파일 5 s에서 속도·가속 한도와 정확히 같다"),
                        fps=fps, q_deg=np.round(traj, 3).tolist())
    def tmin(qa, qb):
        dd = np.abs(np.asarray(qb) - np.asarray(qa))
        return round(float(np.max(np.maximum(2 * dd / VMAX, 2 * np.sqrt(dd / AMAX)))), 2)
    R["posture_transition_min_time_s"] = dict(
        note="삼각 프로파일, 관절 속도·가속 한도(final_spec 5절) 안에서 필요한 최소 시간. 5 s를 넘으면 5 s 명령은 거부 대상",
        **{f"{a}->{b}": tmin(P[a]["q_deg"], P[b]["q_deg"]) for a, b in (("rest", "sit"), ("sit", "recline"), ("sit", "stand"), ("recline", "stand"), ("stand", "rest"), ("recline", "rest"))},
        best_pair_search=dict(sit_to_recline_s=5.69, sit_to_stand_s=8.56, note="앉기 후보(R-02 30 mm 이하)와 목표 후보(기대기 30 mm 이하, 서기 최소+5 mm) 쌍 전체에서 찾은 최소 시간(explore_move.py)"))
    # --- power-loss return, longest path
    start = np.array([-69.1, -35, 53, -13, 90, -92.0])
    pre = np.array([-69.1, 20, 56.6 - 1.87, -43, 0, 0]); fin = np.array([-69.1, 20, 56.6, -43, 0, 0])
    w1 = start.copy(); w1[3] = -43                                   # seg1: J4 down first
    w2 = w1.copy(); w2[4] = 0; w2[5] = 0                             # seg2: J5, J6 -> 0
    # 2026-12-22: 구간 시간을 고정값(6.80·9.71·6.80·1.87 s) 대신 관절 속도(복귀 10°/s, 받침 접근 1°/s)와
    # 관절별 가속 한도(final_spec 5절, 받침 접근 2°/s²)를 지키는 최소 시간으로 정한다(이전 값은 J6 가속 19.6°/s²).
    P_ = CFG["power"]
    lim = lambda a, b, i: (limited_time(b - a, P_["approach_deg_s"], P_["approach_accel_deg_s2"]) if i == 3
                           else limited_time(b - a, P_["return_deg_s"], np.minimum(AMAX, 2 * P_["return_deg_s"])))
    segs = [("J4 먼저 내림(−13 → −43°)", start, w1), ("J5·J6 0° 복귀", w1, w2),
            ("하강 J2 −35 → +20°, J3 53 → 54.73°", w2, pre), ("받침 접근 1°/s (J3 마지막 1.87°)", pre, fin)]
    segs = [(nm, a, b, *lim(a, b, i)) for i, (nm, a, b) in enumerate(segs)] + [("안착·체결 유지", fin, fin, P_["pad_hold_s"], 0.0)]
    rows, tt, t0, seg_info = [], [], 0.0, []
    for i, (nm, a, b, dur, ta) in enumerate(segs):
        n = int(round(dur * fps)); ts = np.linspace(0, dur, n + 1)[(1 if i else 0):]
        dd = np.abs(b - a); big = float(dd.max())
        frac = ramp_fraction(ts, dur, ta) if big > 0 else np.zeros_like(ts)
        for tsi, f in zip(ts, frac):
            rows.append(a + (b - a) * f); tt.append(t0 + tsi)
        seg_info.append(dict(name=nm, t_start_s=round(t0, 2), duration_s=round(dur, 2), from_deg=a.tolist(), to_deg=b.tolist(),
                             max_joint_move_deg=round(big, 2), peak_speed_deg_s=round(float(np.max(np.abs(np.diff(frac * big)) / np.diff(ts))) if len(ts) > 1 and big > 0 else 0.0, 2)))
        t0 += dur
    rows = np.array(rows); tt = np.array(tt)
    gaps = []; hit_t = []
    for ti, q in zip(tt[::3], rows[::3]):
        r = chk.check(q.tolist(), True)
        if r["self_hits"] or r["desk_hits"]:
            hit_t.append(round(float(ti), 2))
        gaps.append(r["min_gap_mm"]["monitor-desk"])
    R["power_loss_return"] = dict(start_deg=start.tolist(), end_deg=fin.tolist(), speed_deg_s=10, approach_deg_s=1,
                                  total_s=round(t0, 2), deadline_s=CFG["power"]["descent_s"], doc_longest_s=CFG["power"]["longest_return_s"],
                                  segments=seg_info, collision_samples_with_hits_s=hit_t, min_monitor_desk_gap_mm=float(min(gaps)),
                                  note="시작 각도는 D06-4의 G-H1 계산 모델 최장 경로 값. 구간 시간은 관절 속도·가속 한도를 지키는 최소 시간(2026-12-22 재시간화). v14 각도에서 구간별 관절 배분과 끝 자세(v14 쉬는 자세, J1 유지)는 이 재현에서 정했다. G-H1과 v14의 각도 기준 대응은 미확인(D06-3). v14 쉬는 자세의 받침 접촉은 형상에 없다(화면–J1 패드 약 155 mm).",
                                  fps=fps, t_s=np.round(tt, 3).tolist(), q_deg=np.round(rows, 3).tolist())
    OUT.write_text(json.dumps(R, ensure_ascii=False, indent=1), encoding="utf-8")
    # summary
    print("reach table", json.dumps(tbl, ensure_ascii=False))
    for k, v in P.items():
        print(k, v.get("q_deg"), v.get("eye_screen_distance_m"), v.get("height_error_mm"), v.get("screen_tilt_deg"),
              (v.get("collision") or {}).get("self_hits"), (v.get("collision") or {}).get("desk_hits"))
    print("72:", nself, "self,", ndesk, "desk"); print(json.dumps(inter)); print(json.dumps(demo)[:400])
    print(R["posture_transition_min_time_s"]); print("move", R["move_5s"]["delta_deg"], R["move_5s"]["peak_speed_deg_s"], R["move_5s"]["within_limits"], hits)
    print("return", t0, hit_t[:10], min(gaps)); print(json.dumps(seg_info, ensure_ascii=False)[:1500])


if __name__ == "__main__":
    main()
