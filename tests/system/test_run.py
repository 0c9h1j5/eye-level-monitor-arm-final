"""통합 실행 한 장면(python -m eye_level_arm.run)을 끝까지 돌리고 같은 기록에서 요구별로 채점한다.

사람 입력(눈 위치·손바닥·자세 변화·정지 입력·생존 신호)은 시뮬레이션 값이다. 정지 입력(R-11)과 연결 끊김(R-18)은
따로 넣어 따로 채점하고, 대본이 다루지 않은 요구는 "미판정"이다.
"""
import csv
import json

import numpy as np
import pytest

from eye_level_arm.run import Scenario, run, score


@pytest.fixture(scope="module")
def result(tmp_path_factory):
    out = tmp_path_factory.mktemp("run")
    return out, run(out)


def by_req(rows, req):
    return [r for r in rows if r["requirement"] == req]


def test_alignments_pass_with_values_and_verdicts_in_separate_columns(result):
    _, rows = result
    initial, *timed = by_req(rows, "R-03")
    assert initial["verdict"] == "참고" and initial["unit"] == "s" and float(initial["value"]) > 0
    assert len(timed) == 2
    for r in timed:
        assert r["verdict"] == "합격" and r["unit"] == "s" and float(r["value"]) <= 6.0
    assert all(r["verdict"] == "합격" for r in by_req(rows, "R-01") + by_req(rows, "R-02"))


def test_stop_input_and_link_loss_are_scored_separately(result):
    _, rows = result
    r11 = by_req(rows, "R-11")
    assert len(r11) == 1 and r11[0]["verdict"] == "합격" and float(r11[0]["value"]) <= 1.0
    r18 = by_req(rows, "R-18")
    assert len(r18) == 2 and all(r["verdict"] == "합격" for r in r18)
    assert by_req(rows, "R-12")[0]["verdict"] == "합격"


def test_untested_requirements_are_not_judged(result):
    _, rows = result
    for req in ("R-06", "R-08·R-10", "R-13", "R-19", "R-22"):
        assert by_req(rows, req)[0]["verdict"] == "미판정"


def test_r15_needs_r11(result):
    out, rows = result
    assert [r for r in by_req(rows, "R-15") if "동시" in r["item"]][0]["verdict"] == "합격"
    # 같은 기록에서 정지 확인만 늦추면 R-11이 불합격이고 R-15도 불합격이다(재검수 채점 반례)
    trace = list(csv.DictReader(open(out / "trace.csv", encoding="utf-8")))
    sc = Scenario()
    for r in trace:
        if sc.button_on_t <= float(r["t"]) <= sc.button_on_t + 1.3:
            r["stopped"] = "0"
    late = out / "late"
    late.mkdir()
    (late / "events.jsonl").write_text((out / "events.jsonl").read_text(encoding="utf-8"), encoding="utf-8")
    rows2 = score(trace, sc, late)
    assert by_req(rows2, "R-11")[0]["verdict"] == "불합격"
    assert [r for r in by_req(rows2, "R-15") if "동시" in r["item"]][0]["verdict"] == "불합격"


def test_replanning_decelerates_without_command_jump(result):
    out, _ = result
    rows = list(csv.DictReader(open(out / "command.csv", encoding="utf-8")))
    t = np.array([float(r["t"]) for r in rows])
    q = np.array([[float(r[f"cmd{j}_deg"]) for j in range(1, 7)] for r in rows])
    v = np.diff(q, axis=0) / np.diff(t)[:, None]
    a = np.diff(v, axis=0) / np.diff(t)[1:, None]
    # 선 뒤 보정(27.5 s 무렵)은 감속(150 ms) 뒤 다시 출발한다: 명령 가속은 감속 경사 수준(수십 °/s²)을 넘지 않는다
    assert np.abs(a).max() < 200


def test_record_files(result):
    out, _ = result
    assert (out / "events.jsonl").read_text(encoding="utf-8").count('"state"') >= 8
    assert '"descend_plan": "ok"' in (out / "events.jsonl").read_text(encoding="utf-8")


def _rescore(result, name, change, palms_kept=None):
    """같은 기록을 한 가지씩만 바꿔 다시 채점한다(재검수 채점 교란)."""
    out, _ = result
    trace = list(csv.DictReader(open(out / "trace.csv", encoding="utf-8")))
    for r in trace:
        change(r, float(r["t"]))
    d = out / name
    d.mkdir()
    lines = (out / "events.jsonl").read_text(encoding="utf-8").splitlines()
    if palms_kept is not None:
        palms = [x for x in lines if '"palm"' in x]
        lines = [x for x in lines if '"palm"' not in x or x in palms[:palms_kept]]
    (d / "events.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return score(trace, Scenario(), d)


def verdict(rows, req, word=""):
    return [r["verdict"] for r in by_req(rows, req) if word in r["item"]]


def test_r15_needs_r01_r02_and_flags_inconsistent_records(result):
    rows = _rescore(result, "r01", lambda r, t: r.update(dist_m="0.74") if t < 12 else None)
    assert "불합격" in verdict(rows, "R-01", "앉기")
    assert verdict(rows, "R-15", "동시") == ["불합격"]


def test_stop_input_is_taken_from_the_record_not_the_script(result):
    rows = _rescore(result, "nobutton", lambda r, t: r.update(button="0"))
    assert verdict(rows, "R-11") == ["미판정"] and verdict(rows, "R-12") == ["미판정"]
    assert verdict(rows, "R-15", "동시") == ["불합격"]


def test_stop_must_be_kept_until_resume(result):
    rows = _rescore(result, "moved", lambda r, t: r.update(stopped="0") if 42.6 <= t < 43.6 else None)
    assert verdict(rows, "R-11") == ["불합격"] and verdict(rows, "R-12") == ["불합격"]


def test_rest_arrival_checks_all_of_j2_to_j6(result):
    rows = _rescore(result, "wrist", lambda r, t: r.update(q6_deg="5"))
    assert verdict(rows, "R-18", "쉬는 자세") == ["불합격"]


def test_missing_second_palm_fails_without_exception(result):
    rows = _rescore(result, "onepalm", lambda r, t: None, palms_kept=1)
    assert verdict(rows, "R-12") == ["불합격"]


def test_replanning_waits_for_joints_to_stop(result):
    out, _ = result
    ev = [json.loads(x) for x in (out / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    speeds = [e["joint_speed_deg_s"] for e in ev if "joint_speed_deg_s" in e]
    assert len(speeds) >= 4 and max(speeds) < 0.5             # 모든 계획(보정 포함)은 관절이 멈춘 뒤


@pytest.mark.parametrize("script,planned", [
    ([(0.5, "register"), (1.0, "palm"), (8.0, "link_loss"), (36.0, "end")], True),    # 앉기 맞춤을 마친 뒤 끊김
    ([(0.5, "register"), (2.0, "link_loss"), (5.0, "end")], False),                  # 쉬는 자세에서 끊김
])
def test_link_loss_always_ends_at_rest(tmp_path, script, planned):
    run(tmp_path, script)
    ev = (tmp_path / "events.jsonl").read_text(encoding="utf-8")
    trace = list(csv.DictReader(open(tmp_path / "trace.csv", encoding="utf-8")))
    last = trace[-1]
    rest = (20, 56.6, 0, 0, 0)
    assert all(abs(float(last[f"q{j}_deg"]) - v) < 0.5 for j, v in zip(range(2, 7), rest))
    assert ev.count('"descend_plan": "ok"') == (1 if planned else 0)     # 이미 쉬는 자세면 계획하지 않고 그대로
    if planned:
        assert '"state": "S1"' in ev.split('"state": "S6"')[0]               # 맞춤을 마친(S1) 뒤에 끊겼다


def test_skipped_return_check_is_recorded_once(result):
    # 판정 함수 없이 돌면 정전 복귀 확인을 생략했다는 기록을 한 번 남긴다(명세 root_run 8)
    out, _ = result
    assert (out / "events.jsonl").read_text(encoding="utf-8").count("정전 복귀 확인 생략") == 1


def test_no_skip_record_when_a_return_check_is_given(tmp_path):
    run(tmp_path, [(0.5, "register"), (1.0, "end")], return_check=lambda q_goal: True)
    assert "정전 복귀 확인 생략" not in (tmp_path / "events.jsonl").read_text(encoding="utf-8")
