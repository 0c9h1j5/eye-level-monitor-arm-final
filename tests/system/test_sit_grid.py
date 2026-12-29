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
    assert (sum(t > 6 for t in up), sum(t > 6 for t in down)) == (6, 2)
    assert sum(max(a, b) > 6 for a, b in zip(up, down)) == 6
    assert (max(up), max(down)) == (6.48, 6.13)
