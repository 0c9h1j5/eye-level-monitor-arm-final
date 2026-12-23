"""정전 복귀와 사람 거리 계산 결과(docs/reference/final/power_loss)와 문서·코드 규칙이 맞는지."""
import csv
import json
from pathlib import Path

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import ReturnCheck
from eye_level_arm.safety.return_route import has_return

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "docs/reference/final/power_loss"
NAMES = {"O1": "O1_repo", "O3": "O3_align_skip_lift", "O4": "O4_align_fold_then_J2", "O6": "O6_fold_then_align_J2",
         "R50": "R50_retreat", "R100": "R100_retreat", "O5": "O5_front_J56_J34_J1_J2"}
BLOCKED = [14, 75, 94, 113, 115, 124, 160, 168, 172, 185, 207, 231]


def rows():
    return list(csv.DictReader(open(DATA / "power_loss_routes.csv", encoding="utf-8-sig")))


def evaluate_from(row):
    """표의 순서별 사람 거리와 통과 여부로 만든 계산 함수(사람 외 조건은 통과 여부에 묶여 있어 충돌 1로 둔다)."""
    def evaluate(order):
        name = NAMES[order]
        mm = {p: float(row[f"{name}:{p}_mm"]) / 1000 for p in ("sit", "recline", "stand")}
        people_ok = all(v >= 0.05 for v in mm.values())
        other_fail = row[f"{name}:ok"] != "1" and people_ok
        return ReturnCheck(person_min_m=mm, collisions=int(other_fail), interlock_violations=0, duration_s=20.0)
    return evaluate


def test_sequence_covers_every_order_in_the_data_except_o5():
    # O5(J1을 0°로 돌림)는 J1을 돌린 채 내려온다는 요구에 맞지 않아 후보에서 뺐다
    assert set(load_config()["return_order"]["sequence"]) == set(NAMES) - {"O5"}


def test_usual_starts_all_have_a_return_and_the_closest_is_the_standing_person():
    usual = [r for r in rows() if r["kind"] == "usual"]
    assert len(usual) == 67 and all(r["blocked"] == "0" for r in usual)
    assert all(has_return(evaluate_from(r)) for r in usual)
    s = json.loads((DATA / "power_loss_clearance_summary.json").read_text(encoding="utf-8"))["usual_starts"]
    assert s["by_order"]["O1_repo"]["person_min_mm"] == {"sit": 96.3, "recline": 56.8, "stand": 51.1}


def test_rule_blocks_exactly_the_twelve_starts_without_a_return():
    routes = [r for r in rows() if r["kind"] != "usual"]
    assert len(routes) == 230
    blocked = sorted(int(r["start"]) for r in routes if not has_return(evaluate_from(r)))
    assert blocked == BLOCKED == sorted(int(r["start"]) for r in routes if r["blocked"] == "1")


def test_return_time_and_reserve_with_and_without_blocking():
    p = json.loads((DATA / "power_selected_vs_repo.json").read_text(encoding="utf-8"))
    assert p["selected|stall0|hold"]["duration_s_incl_pad_hold"][1] == 29.96 and p["selected|stall0|hold"]["over_30s"] == 0
    assert p["selected|stall5|hold"]["over_30s"] == 103 and p["selected|stall10|hold"]["over_30s"] == 187
    assert p["selected|stall10|hold"]["bank"]["4S6P"]["pass_n"] == 170
    assert p["selected|stall10|hold"]["bank"]["4S6P_open1"]["pass_n"] == 154
    assert p["selected|stall5|hold"]["bank"]["4S6P_open1"]["pass_n"] == 229
