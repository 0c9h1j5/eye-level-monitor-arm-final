"""통합 실행 한 장면(python -m eye_level_arm.run)을 끝까지 돌리고 같은 기록에서 요구별로 채점한다.

사람 입력(눈 위치·손바닥·자세 변화·정지 입력·생존 신호)은 시뮬레이션 값이다. 정지 입력(R-11)과 연결 끊김(R-18)은
따로 넣어 따로 채점하고, 대본이 다루지 않은 요구는 "미판정"이다.
"""
import csv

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
    for r in by_req(rows, "R-03"):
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
