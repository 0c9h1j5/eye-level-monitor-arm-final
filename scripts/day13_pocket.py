"""uv run --no-project --with build123d python scripts/day13_pocket.py"""
import re
from pathlib import Path

import build123d as bd

for path in sorted(Path("models").glob("*/*.step")):
    names = re.findall(r"MANIFOLD_SOLID_BREP\('([^']*)'", path.read_text(errors="ignore"))
    if "Monitor_Camera" not in names:
        continue
    solids = bd.import_step(str(path)).solids()
    assert len(solids) == len(names)
    shell = solids[names.index("Monitor_Shell")]
    window = solids[names.index("Monitor_Camera")].bounding_box()
    x, _, z = window.center()
    pocket = bd.Pos(x, window.max.Y+6.5, z)*bd.Box(42,13,10.9)
    print(path, window, pocket.volume, (shell & pocket).volume)
