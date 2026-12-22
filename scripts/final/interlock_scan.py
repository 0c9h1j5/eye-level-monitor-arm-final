"""J4 sweep at J2 +20, J5 0, J6 0 for J3 in (56.6, 58.5): min gaps monitor-pad / monitor-column(body w/o pad) / monitor-base / monitor-link1 / monitor-desk.
Result goes to docs/reference/final/mujoco_results.json as interlock_j4_scan.
Usage: python interlock_scan.py <raw_mesh_dir> <out.json>"""
import json, sys
from pathlib import Path
import numpy as np, trimesh, fcl
sys.path.insert(0, str(Path(__file__).parent))
from kin import fk, SOLIDS, CLAMP_INNER_Y, DESK_Z
MESH, OUT = Path(sys.argv[1]), Path(sys.argv[2])

def bvh(names):
    m = trimesh.util.concatenate([trimesh.load(MESH / f"{n}.stl") for n in names])
    b = fcl.BVHModel(); b.beginModel(len(m.vertices), len(m.faces)); b.addSubModel(m.vertices.astype(np.float64), m.faces.astype(np.int32)); b.endModel(); return b
M = {"monitor": bvh(SOLIDS["monitor"]), "pad": bvh(["J1_RestPad"]), "column": bvh(["J1_Column"]), "base": bvh(SOLIDS["base"]),
     "link1": bvh(SOLIDS["link1"]), "wrist": bvh(SOLIDS["wrist"]), "gimbal": bvh(SOLIDS["gimbal"])}
desk = fcl.CollisionObject(fcl.Box(1500, 700, 30), fcl.Transform(np.array([0, CLAMP_INNER_Y - 350, DESK_Z - 15])))
BODY = {"monitor": "monitor", "pad": "column", "column": "column", "base": "base", "link1": "link1"}

def gaps(q):
    T = fk(q)
    o = {k: fcl.CollisionObject(M[k], fcl.Transform(T[BODY[k]][:3, :3], T[BODY[k]][:3, 3])) for k in BODY}
    def d(a, b):
        if fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()):
            return 0.0
        return round(float(fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())), 2)
    return dict(pad=d(o["monitor"], o["pad"]), column=d(o["monitor"], o["column"]), base=d(o["monitor"], o["base"]),
                link1=d(o["monitor"], o["link1"]), desk=d(o["monitor"], desk))

res = {}
for j3 in (56.6, 58.5):
    rows = []
    for j4 in np.arange(-43, 48.001, 0.5):
        g = gaps([0, 20, j3, float(j4), 0, 0]); rows.append(dict(J4=float(round(j4, 1)), **g))
    free = [r["J4"] for r in rows if min(r["pad"], r["column"], r["base"], r["link1"], r["desk"]) > 0]
    # contiguous free intervals
    iv, start, prev = [], None, None
    for r in rows:
        ok = min(r["pad"], r["column"], r["base"], r["link1"], r["desk"]) > 0
        if ok and start is None: start = r["J4"]
        if not ok and start is not None: iv.append([start, prev]); start = None
        prev = r["J4"]
    if start is not None: iv.append([start, prev])
    res[f"J3={j3}"] = dict(free_intervals_J4=iv, rows=rows)
    print(j3, iv, "min base gap over free:", min(r["base"] for r in rows if r["J4"] in free), "at", min((r for r in rows if r["J4"] in free), key=lambda r: r["base"])["J4"])
OUT.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
