"""Power-loss return of the final model using the repo's re-timed schedule (scripts/check_return_paths.py, 230 valid G-H1 routes),
collision-checked on the STEP meshes, plus a full-range rule sweep with the same timing rules.
Usage: python return_paths.py <repo_final> <raw_mesh_dir> <results.json>"""
import itertools, json, math, sys
from pathlib import Path
import numpy as np
REPO, MESH, RES = Path(sys.argv[1]).resolve(), sys.argv[2], Path(sys.argv[3])
sys.path.insert(0, str(REPO / "src")); sys.path.insert(0, str(REPO / "scripts")); sys.path.insert(0, str(Path(__file__).parent))
import check_return_paths as C
from collide import Checker
from kin import CLAMP_INNER_Y, JOINTS

chk = Checker(MESH, desk_back_y=CLAMP_INNER_Y)
P = C.POWER; DT = C.DT
hit = lambda q: (lambda r: bool(r["self_hits"] or r["desk_hits"]))(chk.check(list(np.degrees(q))))
idx = C.valid_routes(); rows = []
for i in idx:
    route = C.ROUTES["routes"][i]
    qs = [q for q, _, _ in C.samples(route)]
    dur, vmax, amax = C.timing(route)
    hits = [round(k * DT, 2) for k in range(0, len(qs), 10) if hit(qs[k])]
    rows.append(dict(route=int(i), start_deg=route["start_deg"], duration_s=round(dur, 3), hits_s=hits[:5], n_hits=len(hits),
                     peak_accel_deg_s2=np.round(amax, 2).tolist()))
dur = np.array([r["duration_s"] for r in rows]); k = int(dur.argmax()); L = rows[k]
route = C.ROUTES["routes"][L["route"]]
pts = C.waypoints(route)
seg_names = ["들어 올림(G-H1 경유 각도)", "J5·J6 0° 정렬", "쉬는 자세 직전(J3 −1.87°)", "받침 접근 1°/s·2°/s²"]
segs, t0 = [], 0.0
for n, (a, b) in enumerate(zip(pts, pts[1:])):
    approach = n == 3
    speed = np.ones(6) * (P["approach_deg_s"] if approach else P["return_deg_s"])
    accel = np.ones(6) * P["approach_accel_deg_s2"] if approach else np.minimum(np.asarray(C.JOINT["cmd_accel_deg_s2"], float), 2 * speed)
    T, ta = C.segment_time(np.degrees(b - a), speed, accel)
    nsamp = max(1, math.ceil(T / DT - 1e-9)) if T > 0 else 0
    segs.append(dict(name=seg_names[n], t_start_s=round(t0, 2), duration_s=round(nsamp * DT, 2), from_deg=np.round(np.degrees(a), 2).tolist(), to_deg=np.round(np.degrees(b), 2).tolist()))
    t0 += nsamp * DT
segs.append(dict(name="안착·체결 유지", t_start_s=round(t0, 2), duration_s=P["pad_hold_s"], from_deg=np.round(np.degrees(pts[-1]), 2).tolist(), to_deg=np.round(np.degrees(pts[-1]), 2).tolist()))
qs = np.degrees(np.array([q for q, _, _ in C.samples(route)] + [pts[-1]] * int(round(P["pad_hold_s"] / DT))))
tt = np.arange(len(qs)) * DT; fps = 30; t30 = np.arange(0, tt[-1] + 1e-9, 1 / fps)
q30 = np.array([np.interp(t30, tt, qs[:, j]) for j in range(6)]).T
gaps = [chk.check(q.tolist(), True)["min_gap_mm"]["monitor-desk"] for q in q30[::15]]
rest = [float(x) for x in np.degrees(pts[-1])]
rest_chk = chk.check(rest, True)
import fcl
from kin import fk, BODIES
T = fk(rest); obj = {b: fcl.CollisionObject(chk.models[b], fcl.Transform(T[b][:3, :3], T[b][:3, 3])) for b in BODIES}
pad_gap = float(fcl.distance(obj["monitor"], obj["column"], fcl.DistanceRequest(), fcl.DistanceResult()))
R = json.loads(RES.read_text(encoding="utf-8"))
R["power_loss_return"] = dict(
    source="저장소 eye-level-monitor-arm-final 0721f5b scripts/check_return_paths.py 재시간화(관절별 가속 한도, 받침 접근 J3 1.87° 1°/s·2°/s², 유지 1 s), models/gh1/return_routes.json 유효 230경로",
    routes=len(rows), duration_range_s=[round(float(dur.min()), 2), round(float(dur.max()), 2)], over_deadline=int((dur > P["descent_s"]).sum()),
    routes_with_collision=int(sum(r["n_hits"] > 0 for r in rows)), collision_routes=[r for r in rows if r["n_hits"]][:20],
    longest_route=L["route"], start_deg=L["start_deg"], end_deg=rest, total_s=round(float(tt[-1] + DT), 2), deadline_s=P["descent_s"],
    doc_longest_s=P["longest_return_s"], segments=segs, collision_samples_with_hits_s=L["hits_s"], min_monitor_desk_gap_mm=float(min(gaps)),
    rest_monitor_column_gap_mm=round(pad_gap, 3), rest_monitor_desk_gap_mm=rest_chk["min_gap_mm"]["monitor-desk"],
    note="230경로 시작 각도(G-H1)를 최종 모델 각도에 그대로 적용(저장소 계산과 같은 가정). 충돌은 0.1 s 간격 STEP 메시 검사.",
    fps=fps, t_s=np.round(t30, 3).tolist(), q_deg=np.round(q30, 3).tolist(), all_routes=rows)

# full-range rule sweep with the same timing rules (no G-H1 lift waypoint): start -> J5,J6 0 -> staging -> pad
def rule(q0):
    q0 = np.radians(q0); rest_r = np.radians(rest)
    align = q0.copy(); align[4:] = 0
    pad = align.copy(); pad[1:4] = rest_r[1:4]
    stag = pad.copy(); stag[P["approach_joint"] - 1] -= math.radians(P["approach_deg"])
    t = 0.0; path = []
    for n, (a, b) in enumerate(((q0, align), (align, stag), (stag, pad))):
        approach = n == 2
        speed = np.ones(6) * (P["approach_deg_s"] if approach else P["return_deg_s"])
        accel = np.ones(6) * P["approach_accel_deg_s2"] if approach else np.minimum(np.asarray(C.JOINT["cmd_accel_deg_s2"], float), 2 * speed)
        t += C.segment_time(np.degrees(b - a), speed, accel)[0]
        path += [a + (b - a) * f for f in np.linspace(0, 1, 21)]
    return t + P["pad_hold_s"], path
lo3 = JOINTS[2][3]; j3s = np.unique(np.r_[np.arange(lo3, 58.5, 10.0), 58.5, 53.0]); cand = []
for j2, j3, j4, j5, j6 in itertools.product((-35, -20, 0, 20), j3s, (-43, -20, 0, 20, 48), (-93, 0, 93), (-92, 0, 92)):
    q = [0.0, j2, float(j3), j4, j5, j6]
    if hit(np.radians(q)):
        continue
    t, path = rule(q); cand.append((t, q, path))
cand.sort(key=lambda x: -x[0]); skipped = 0; longest = None
for t, q, path in cand:
    if any(hit(p) for p in path[::2]):
        skipped += 1; continue
    longest = (t, q); break
R["power_loss_return_sweep"] = dict(method="전 범위 재현 규칙: 시작 → J5·J6 0° → 쉬는 자세 직전(J3 −1.87°) → 받침 접근, 저장소와 같은 속도(10 °/s)·관절별 가속 한도, 받침 접근 1 °/s·2 °/s², 유지 1 s. G-H1 들어 올림 경유점은 없음. 시작 격자 J2 4 × J3 10° × J4 5 × J5·J6 3, 시작·경로 충돌 없는 것만",
                                    starts_checked=len(cand), longest_s=round(longest[0], 2) if longest else None, longest_start_deg=longest[1] if longest else None,
                                    skipped_for_path_collision=skipped)
RES.write_text(json.dumps(R, ensure_ascii=False, indent=1), encoding="utf-8")
print("routes", len(rows), "range", dur.min(), dur.max(), "longest", L["route"], L["start_deg"], "collide routes", R["power_loss_return"]["routes_with_collision"],
      "min gap", min(gaps), "pad gap", pad_gap, "rest desk", rest_chk["min_gap_mm"]["monitor-desk"], "sweep", R["power_loss_return_sweep"]["longest_s"], R["power_loss_return_sweep"]["longest_start_deg"], skipped)
print(json.dumps(segs, ensure_ascii=False)[:800])
