"""Exact triangle-mesh interference between the 7 v14 components (21 pairs) and the desk slab, via FCL."""
import itertools
from pathlib import Path
import numpy as np
import trimesh
import fcl
from kin import BODIES, SOLIDS, fk, DESK_Z, CLAMP_INNER_Y

PAIRS = list(itertools.combinations(BODIES, 2))  # 21


class Checker:
    def __init__(self, mesh_dir, desk_back_y=CLAMP_INNER_Y, desk_depth=700.0, desk_t=30.0, desk_w=1500.0):
        mesh_dir = Path(mesh_dir)
        self.models = {}
        for b in BODIES:
            m = trimesh.util.concatenate([trimesh.load(mesh_dir / f"{s}.stl") for s in SOLIDS[b]])
            bvh = fcl.BVHModel(); bvh.beginModel(len(m.vertices), len(m.faces))
            bvh.addSubModel(m.vertices.astype(np.float64), m.faces.astype(np.int32)); bvh.endModel()
            self.models[b] = bvh
        # desk top slab: back edge at clamp inner face, top at DESK_Z
        self.desk = fcl.CollisionObject(fcl.Box(desk_w, desk_depth, desk_t),
                                        fcl.Transform(np.array([0, desk_back_y - desk_depth/2, DESK_Z - desk_t/2])))

    def objects(self, q):
        T = fk(q)
        return {b: fcl.CollisionObject(self.models[b], fcl.Transform(T[b][:3, :3], T[b][:3, 3])) for b in BODIES}

    def check(self, q, with_distance=False):
        obj = self.objects(q)
        hits = []
        for a, b in PAIRS:
            req = fcl.CollisionRequest(num_max_contacts=1, enable_contact=True); res = fcl.CollisionResult()
            if fcl.collide(obj[a], obj[b], req, res):
                hits.append(dict(pair=[a, b], point_mm=np.round(res.contacts[0].pos, 1).tolist()))
        desk_hits = []
        for b in BODIES[1:]:
            res = fcl.CollisionResult()
            if fcl.collide(obj[b], self.desk, fcl.CollisionRequest(), res):
                desk_hits.append(b)
        out = dict(self_hits=hits, desk_hits=desk_hits)
        if with_distance:
            out["min_gap_mm"] = self.min_gaps(obj)
        return out

    def min_gaps(self, obj, pairs=None):
        gaps = {}
        for a, b in pairs or [("monitor", x) for x in ("base", "column", "link1", "link2")]:
            res = fcl.DistanceResult()
            d = fcl.distance(obj[a], obj[b], fcl.DistanceRequest(enable_nearest_points=True), res)
            gaps[f"{a}-{b}"] = round(float(d), 2)
        res = fcl.DistanceResult()
        gaps["monitor-desk"] = round(float(fcl.distance(obj["monitor"], self.desk, fcl.DistanceRequest(), res)), 2)
        return gaps
