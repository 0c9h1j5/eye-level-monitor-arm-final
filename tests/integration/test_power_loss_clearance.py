"""정전 복귀와 사람 거리 계산 결과(docs/reference/final/power_loss)와 문서·코드 규칙이 맞는지."""
import csv
import json
from pathlib import Path

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import ReturnCheck
from eye_level_arm.safety.return_route import has_return, select_order

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "docs/reference/final/power_loss"
NAMES = {"O1": "O1_repo", "O3": "O3_align_skip_lift", "O4": "O4_align_fold_then_J2", "O6": "O6_fold_then_align_J2",
         "R50": "R50_retreat", "R100": "R100_retreat"}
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


def test_sequence_and_data_use_the_same_six_orders_without_o5():
    # O5(J1을 0°로 돌림)는 J1을 돌린 채 내려온다는 요구에 맞지 않아 후보와 자료 모두에서 뺐다
    assert set(load_config()["return_order"]["sequence"]) == set(NAMES)
    assert not any("O5" in c for c in rows()[0])


def test_usual_starts_all_have_a_return_and_the_closest_is_the_standing_person():
    usual = [r for r in rows() if r["kind"] == "usual"]
    assert len(usual) == 67 and all(r["blocked"] == "0" for r in usual)
    assert all(has_return(evaluate_from(r)) for r in usual)
    s = json.loads((DATA / "power_loss_clearance_summary.json").read_text(encoding="utf-8"))["usual_starts"]
    assert s["by_order"]["O1_repo"]["person_min_mm"] == {"sit": 96.3, "recline": 184.9, "stand": 51.1}


def test_rule_blocks_exactly_the_twelve_starts_without_a_return():
    routes = [r for r in rows() if r["kind"] != "usual"]
    assert len(routes) == 230
    blocked = sorted(int(r["start"]) for r in routes if not has_return(evaluate_from(r)))
    assert blocked == BLOCKED == sorted(int(r["start"]) for r in routes if r["blocked"] == "1")


def test_return_time_and_reserve_with_and_without_blocking():
    # 막힘 시간은 4 s 제동 한도를 적용하지 않은 가정의 총 경과시간(R-19 기한 판정과 별도). 통과 218개와 230개 전체를 나눈다
    p = json.loads((DATA / "power_selected_vs_repo.json").read_text(encoding="utf-8"))
    assert p["selected|passed|0"]["n"] == 218 and p["selected|all230|0"]["n"] == 230
    assert p["selected|passed|0"]["elapsed"] == [11.38, 29.86] and p["selected|passed|0"]["over30"] == 0
    assert [p[f"selected|passed|{s}"]["over30"] for s in (5, 10)] == [79, 171]
    assert [p[f"selected|all230|{s}"]["over30"] for s in (5, 10)] == [84, 179]
    assert (p["selected|passed|10"]["hold:4S6P"], p["selected|passed|10"]["hold:4S6P_open1"]) == (164, 149)
    assert (p["selected|all230|10"]["hold:4S6P"], p["selected|all230|10"]["hold:4S6P_open1"]) == (170, 154)
    assert (p["selected|all230|5"]["hold:4S6P"], p["selected|all230|5"]["hold:4S6P_open1"]) == (230, 229)


def test_longest_return_is_route_50_r100():
    per = list(csv.DictReader(open(DATA / "power_per_route.csv", encoding="utf-8-sig")))
    t, route, order = max((float(r["selected|stall0|hold:elapsed_s"]), r["route"], r["selected_order"])
                          for r in per if r["blocked"] == "0")
    assert (t, route, order) == (29.86, "50", "R100_retreat")
    table = max(float(r["selected_duration_s"]) for r in rows() if r["kind"] != "usual" and r["blocked"] == "0")
    assert round(table - t, 2) == 0.01     # 경로 표는 끝 표본 하나를 더 센 값


def test_first_pass_rule_gives_different_closest_distance_from_farthest_rule():
    # 코드의 첫 통과 규칙과 자료의 가장 먼 순서 규칙은 고르는 순서가 다르다(D06-4)
    def closest(r):
        order = select_order(evaluate_from(r))
        return min(float(r[f"{NAMES[order]}:{p}_mm"]) for p in ("sit", "recline", "stand"))
    usual = [r for r in rows() if r["kind"] == "usual"]
    passed = [r for r in rows() if r["kind"] != "usual" and r["blocked"] == "0"]
    assert min(closest(r) for r in usual) == 51.1
    assert min((closest(r), r["start"]) for r in passed) == (50.3, "225")
    assert min(float(r["selected_min_person_mm"]) for r in passed) == 55.6
