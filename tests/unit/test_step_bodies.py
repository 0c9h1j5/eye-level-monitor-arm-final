"""충돌 검사 묶음(scripts/final/kin.py SOLIDS)이 최종 STEP의 바디 이름을 빠짐없이 덮는지 자동 대조한다."""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "final"))
import kin  # noqa: E402


def test_collision_groups_cover_every_step_body():
    names = set(re.findall(r"MANIFOLD_SOLID_BREP\('([^']*)'", (ROOT / "models/final/monitor_arm.step").read_text(errors="ignore")))
    mapped = set(kin.SOLID_BODY)
    assert names - mapped == set(), f"충돌 묶음에 없는 STEP 바디: {sorted(names - mapped)}"
    assert mapped - names == set(), f"STEP에 없는 이름: {sorted(mapped - names)}"
