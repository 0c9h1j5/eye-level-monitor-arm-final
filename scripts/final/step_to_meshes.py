"""STEP -> per-solid STL meshes (model frame, mm). Geometry unchanged; tessellation only.
Usage: python step_to_meshes.py <monitor_arm.step> <out_dir> [linear_deflection_mm]"""
import json, re, sys
from pathlib import Path
import numpy as np
import trimesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

step, out = Path(sys.argv[1]), Path(sys.argv[2])
defl = float(sys.argv[3]) if len(sys.argv) > 3 else 0.1
ang = float(sys.argv[4]) if len(sys.argv) > 4 else 0.15
out.mkdir(parents=True, exist_ok=True)
names = re.findall(r"MANIFOLD_SOLID_BREP\('([^']*)'", step.read_text(errors="ignore"))
r = STEPControl_Reader(); r.ReadFile(str(step)); r.TransferRoots()
exp = TopExp_Explorer(r.OneShape(), TopAbs_SOLID)
solids = []
while exp.More():
    solids.append(exp.Current()); exp.Next()
assert len(solids) == len(names), (len(solids), len(names))
info = {}
for nm, s in zip(names, solids):
    BRepMesh_IncrementalMesh(s, defl, False, ang, True)
    V, F = [], []
    fe = TopExp_Explorer(s, TopAbs_FACE)
    while fe.More():
        f = TopoDS.Face(fe.Current()); l = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, l)
        if tri is not None:
            tr = l.Transformation(); base = len(V)
            for k in range(1, tri.NbNodes() + 1):
                p = tri.Node(k).Transformed(tr); V.append((p.X(), p.Y(), p.Z()))
            rev = f.Orientation() == TopAbs_REVERSED
            for k in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(k).Get()
                F.append((base+a-1, base+c-1, base+b-1) if rev else (base+a-1, base+b-1, base+c-1))
        fe.Next()
    m = trimesh.Trimesh(np.array(V), np.array(F), process=True)
    m.merge_vertices()
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); c = g.CentreOfMass()
    info[nm] = dict(vol_mm3=g.Mass(), com_mm=[c.X(), c.Y(), c.Z()], bounds_mm=m.bounds.tolist(),
                    faces=int(len(m.faces)), watertight=bool(m.is_watertight))
    m.export(out / f"{nm}.stl")
    print(nm, round(g.Mass()), np.round(m.bounds, 1).tolist(), len(m.faces), m.is_watertight, flush=True)
(out / "solids.json").write_text(json.dumps(info, indent=1))
