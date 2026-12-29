"""대표 서기 선택 내림값을 포함한 55개 앉은 눈의 양방향 전환."""
import csv
import subprocess
import sys
from pathlib import Path


def test_all_sitting_eyes():
    root = Path(__file__).resolve().parents[2]
    output = subprocess.check_output([sys.executable, root/"scripts/final/check_sit_grid.py"], text=True)
    rows = list(csv.DictReader(output.splitlines()))
    assert len({(r["dy_mm"], r["dz_mm"]) for r in rows}) == 55
    up, down = ([float(r[k]) for r in rows] for k in ("to_stand_s", "to_sit_s"))
    assert (sum(t > 6 for t in up), sum(t > 6 for t in down)) == (0, 2)
    assert sum(max(a, b) > 6 for a, b in zip(up, down)) == 2
    assert (max(up), max(down)) == (5.640, 6.130)
    assert {(int(r["dy_mm"]), int(r["dz_mm"])): t for r, t in zip(rows, down) if t > 6} == {
        (-50, -20): 6.130, (-40, -20): 6.060,
    }
    for r in rows:
        angles = tuple(float(r[f"stand_j{j}_deg"]) for j in (2, 3, 4))
        if int(r["dz_mm"]) != -20:
            assert angles == (-6, -42.5, 48)
        elif int(r["dy_mm"]) in (-40, -30, -20, 10, 40):
            assert angles == (-6, -34.79512, 30.79512)
        else:
            assert angles == (-8, -33.29706, 31.29706)
