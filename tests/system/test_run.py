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
    # 같은 목표를 유지하거나 다른 목표로 감속할 때도 명령 가속 한도를 지킨다.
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


def test_demo_replay_and_transition_log(result, tmp_path):
    out, rows = result
    assert run(tmp_path, seed=0) == rows
    for name in ("run_0.csv", "results.csv", "trace.csv", "events.jsonl"):
        assert (tmp_path / name).read_bytes() == (out / name).read_bytes()
    with (out / "run_0.csv").open() as f:
        changes = [(float(x["t_s"]), x["state"]) for x in csv.DictReader(f)]
    events = [json.loads(x) for x in (out / "events.jsonl").read_text().splitlines()]
    assert changes == [(x["t"], x["state"]) for x in events if "state" in x]
    assert all(a[1] != b[1] for a, b in zip(changes, changes[1:]))
    with (out / "results.csv").open() as f:
        summary, = csv.DictReader(f)
    assert summary["seed"] == "0" and summary["passed"] == "1"
    assert float(summary["stand_entry_s"]) == by_req(rows, "R-03")[2]["value"]
    assert summary["revision"]


def test_seed_changes_only_simulated_inputs():
    a, b, other = Scenario(seed=2), Scenario(seed=2), Scenario(seed=3)
    assert a.changes == b.changes != other.changes
    assert a.durations == b.durations != other.durations
    for k in a.offset:
        assert np.array_equal(a.offset[k], b.offset[k])
        assert not np.array_equal(a.offset[k], other.offset[k])
        assert max(abs(a.offset[k])) <= .02


def test_no_script_or_destination_leak(monkeypatch, tmp_path):
    # 대본에 서기가 있지만 관측은 끝까지 앉기. 대본 목적지·정렬 정답을 바꿔도 명령은 같다.
    from eye_level_arm.run import EYES
    original, observed = Scenario.sample, Scenario()
    monkeypatch.setattr(Scenario, "sample", lambda self, t, sim: original(observed, t, sim))
    for name, pose in (("a", "stand"), ("b", "recline")):
        if name == "b":
            observed = Scenario()
            monkeypatch.setitem(EYES, pose, ((0, -.3, .8), (0., 1., 0.)))
        run(tmp_path / name, [(.5, "register"), (1., "palm"), (2., "to_" + pose), (10., "end")])
    a = (tmp_path / "a/events.jsonl").read_text()
    assert a == (tmp_path / "b/events.jsonl").read_text()
    assert a.count('"plan": "ok"') == 1 and '"t": 5.76, "state": "S1"' in a


def test_after_alignment_lean_warns_once_without_follow(monkeypatch, tmp_path):
    from eye_level_arm.decision.fsm import Fsm
    original, step = Scenario.sample, Fsm.step
    warnings = []

    def lean(self, t, sim):
        p = original(self, t, sim)
        if t >= 8:
            p.shoulder_l, p.shoulder_r = (-.2, -.7, .28), (.2, -.7, .28)
        return p

    def record(self, obs):
        cmd = step(self, obs)
        if cmd.warning_sound:
            warnings.append(obs.t)
        return cmd

    monkeypatch.setattr(Scenario, "sample", lean)
    monkeypatch.setattr(Fsm, "step", record)
    run(tmp_path, [(.5, "register"), (1., "palm"), (13., "end")])
    assert warnings == [11.]
    assert (tmp_path / "events.jsonl").read_text().count('"plan": "ok"') == 1


@pytest.mark.parametrize("seed", [7, 9, 11, 13])
def test_tilt_failure_kept_in_episode_summary(tmp_path, seed):
    rows = run(tmp_path, seed=seed)
    assert verdict(rows, "R-14", "서기") == ["합격"]
    from eye_level_arm.run import episode_summary
    rows = _rescore((tmp_path, rows), "overtilt",
                    lambda r,t: r.update(tilt_deg="10.01") if r["posture"]=="stand" else None)
    assert verdict(rows, "R-14", "서기") == ["불합격"]
    summary = episode_summary(rows, seed, "replay")
    assert summary["passed"] == 0 and float(summary["stand_tilt_deg"]) > 10
    assert "면 오차" in summary["failed"]


def test_stored_then_measured_without_destination(monkeypatch, tmp_path):
    import eye_level_arm.run as runner
    # 서기 정답은 관측을 만든 뒤 바꾼다. 11번의 관측은 등록값과 다르다.
    scene = Scenario(seed=11)
    samples = {}
    sim = runner.ArmSim(runner.REST)
    for tick in range(311):
        t = tick / 10
        scene.update(t)
        samples[tick] = scene.sample(t, sim)
    monkeypatch.setattr(Scenario, "sample", lambda self, t, sim: samples[round(t*10)])
    monkeypatch.setitem(runner.EYES, "stand", ((0., -.5, .35), (0., 1., 0.)))
    targets = []
    plan = runner.plan_move

    def capture(q, eye, gaze, *checks):
        if checks:
            targets.append(tuple(eye))
        return plan(q, eye, gaze, *checks)

    monkeypatch.setattr(runner, "plan_move", capture)
    run(tmp_path, runner.SCRIPT[:4] + [(31., "end")], seed=11)
    assert targets[-2] == runner.STORED[0]
    assert targets[-1] == samples[273].eye
    assert targets[-1] != targets[-2] != runner.EYES["stand"][0]


def test_revision_marks_input_changes_only(tmp_path):
    import subprocess
    from eye_level_arm.run import code_revision

    def git(*args):
        subprocess.run(["git", *args], cwd=tmp_path, check=True)

    git("init", "-q")
    git("-c", "user.name=Test", "-c", "user.email=test@users.noreply.github.com",
        "commit", "-qm", "test", "--allow-empty")
    version = code_revision(tmp_path)
    assert version != "unknown"
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs/results.csv").touch()
    assert code_revision(tmp_path) == version
    (tmp_path / "config").mkdir()
    (tmp_path / "config/arm.toml").touch()
    assert code_revision(tmp_path) == version + "-dirty"


@pytest.mark.parametrize("distance,error,elapsed,failed", [
    (.5, -30, 6., None), (.7, 30, 6., None), (.4999, 0, 6., "R-01"),
    (.7001, 0, 6., "R-01"), (.6, -30.01, 6., "R-02"),
    (.6, 30.01, 6., "R-02"), (.6, 0, 6.001, "R-03"),
])
def test_score_matches_episode_alignment_boundaries(result, distance, error, elapsed, failed):
    from eye_level_arm.logging.judge import judge_episode
    # 합성 기록에서만 충돌 0을 가정한다. 서기 시작 25 s 이후 1초 이상 유지.
    def change(row, t):
        if row["posture"] == "stand":
            if t < 31:
                row.update(ok="0", dist_m=".8")
            else:
                row.update(ok="1", dist_m=str(distance), err_mm=str(error))
                row["raw_err_mm"] = str(error - float(row["drop_mm"]))  # 합성 오차에 대응하는 원측정
                if t == 31:
                    row["t"] = str(25 + elapsed)

    rows = _rescore(result, f"edge-{distance}-{error}-{elapsed}", change)
    for req in ("R-01", "R-02", "R-03"):
        assert verdict(rows, req, "서기") == ["불합격" if req == failed else "합격"]
    assert judge_episode(distance, error, elapsed, collisions=0) == ("fail" if failed else "success")


def test_unmeasured_collisions_are_not_zero(result):
    _, rows = result
    collision, = by_req(rows, "R-22")
    assert collision["value"] == "" and collision["verdict"] == "미판정"
    assert "충돌 수" in collision["item"]


def test_summary_pass_is_limited_to_scored_requirements(result):
    out, rows = result
    with (out / "results.csv").open(encoding="utf-8") as f:
        summary, = csv.DictReader(f)
    assert summary["passed"] == "1" and summary["scope"] == "demo_only"
    assert summary["scored_requirements"].split("|") == [
        "R-01", "R-02", "R-03", "R-11", "R-12", "R-14", "R-15", "R-18"]
    missing = {req for row in rows if row["verdict"] == "미판정"
               for req in row["requirement"].split("·")}
    assert missing == set(summary["unjudged"].split("|")) == {
        "R-06", "R-08", "R-10", "R-13", "R-19", "R-22"}
    assert summary["collision_count"] == "" and summary["collision_verdict"] == "미판정"


def test_incomplete_episode_is_not_scoped_success(tmp_path):
    run(tmp_path, [(.5, "register"), (1., "end")])
    with (tmp_path / "results.csv").open(encoding="utf-8") as f:
        summary, = csv.DictReader(f)
    assert summary["passed"] == "0"
    assert {"R-03", "R-11", "R-12", "R-18"} <= set(summary["unjudged"].split("|"))


def test_old_summary_format_cannot_corrupt_existing_logs(tmp_path):
    old = "seed,passed,revision\n0,1,old\n"
    (tmp_path / "results.csv").write_text(old)
    (tmp_path / "run_0.csv").write_text("original")
    with pytest.raises(ValueError, match="--logs"):
        run(tmp_path, [(1., "end")])
    assert (tmp_path / "results.csv").read_text() == old
    assert (tmp_path / "run_0.csv").read_text() == "original"


def test_saved_demo_matches_current_scores_and_summary_except_revision(result):
    from eye_level_arm.run import ROOT
    out, _ = result
    assert (out / "score.csv").read_bytes() == (ROOT / "logs/day13/direct/demo/score.csv").read_bytes()
    with (ROOT / "logs/day13/direct/demo/results.csv").open(encoding="utf-8") as f:
        stored = next(csv.DictReader(f))
    with (out / "results.csv").open(encoding="utf-8") as f:
        current, = csv.DictReader(f)
    assert stored.pop("revision")
    current.pop("revision")
    assert current == stored


def test_day13_missing_all_palms(result):
    assert verdict(_rescore(result, "nopalms", lambda r, t: None, palms_kept=0), "R-12") == ["불합격"]


def test_day13_retreat(tmp_path):
    run(tmp_path, [(.5,"register"),(1.,"palm"),(12.,"to_recline"),(23.,"palm"),(26.,"end")])
    with (tmp_path/"trace.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert sum(r["state"] == "S10" for r in rows) == 20
    assert float(rows[-1]["q2_deg"]) == pytest.approx(11.2, abs=.5)


def test_palm_and_idle_before_stop_fail(result, tmp_path):
    source, _ = result
    events = (source/"events.jsonl").read_text().replace("43.5,", "42.6,")
    (tmp_path/"events.jsonl").write_text(events)
    with (source/"trace.csv").open() as f:
        trace = list(csv.DictReader(f))
    for row in trace:
        t = float(row["t"])
        if 42 <= t < 42.8:
            row["stopped"] = "0"
        if t == 42.6:
            row["state"] = "S1"
    rows = score(trace, Scenario(), tmp_path)
    assert verdict(rows, "R-11") == verdict(rows, "R-12") == ["불합격"]


@pytest.mark.parametrize("key,value,req", [("dist_m", .710, "R-01"), ("err_mm", 60, "R-02")])
def test_endpoint_after_good_entry(result, key, value, req):
    rows = _rescore(result, key, lambda r, t: r.update({key: value, "ok": 0}) if 31 <= t < 38 else None)
    assert verdict(rows, req, "서기") == ["불합격"]


@pytest.mark.parametrize("drop", [49, 100, 170])
def test_standing_drop_requires_evidence(result, drop):
    def change(r, t):
        if r["posture"] == "stand":
            r.update(drop_mm=drop, raw_err_mm=float(r["err_mm"])-drop)
    assert verdict(_rescore(result, str(drop), change), "R-02", "서기") == ["불합격"]


@pytest.mark.parametrize("end", [43.5, 43.9])
def test_second_press_cancels_release(result, end):
    rows = _rescore(result, f"again{end}", lambda r,t: r.update(button=1) if 43.2 <= t < end else None)
    assert verdict(rows, "R-12") == ["불합격"]


@pytest.mark.parametrize("error", [30.004, -30.003, 30., -30.])
def test_raw_height(result, error):
    def change(row, t):
        if t == 37.9:
            row.update(raw_err_mm=error-50, err_mm=round(error,2), ok=int(abs(error)<=30))
    rows = _rescore(result, f"raw{error}", change)
    assert verdict(rows, "R-02", "서기") == ["합격" if abs(error)<=30 else "불합격"]


def test_raw_distance_and_legacy_boundary(result):
    def change(row, t):
        if t == 37.9:
            row.update(dist_m=.499999, ok=0)
    assert verdict(_rescore(result, "outside", change), "R-01", "서기") == ["불합격"]
    def legacy(row, t):
        row.pop("exact_distance", None)
        if t == 37.9:
            row.update(dist_m=.5)
    assert verdict(_rescore(result, "legacy", legacy), "R-01", "서기") == ["미판정"]


def test_between_samples_and_distance_limited_goal(tmp_path, monkeypatch):
    import eye_level_arm.run as r
    target = ((0., -.730, 1.), (0., 1., 0.))
    monkeypatch.setattr(r, "STORED", target)
    monkeypatch.setitem(r.EYES, "stand", target)
    rows = run(tmp_path, [(43.502 if t == 43.5 else t, name) for t, name in r.SCRIPT])
    assert verdict(rows,"R-11") == verdict(rows,"R-12") == ["합격"]
    assert by_req(rows,"R-12")[0]["value"] == 43.502
    assert verdict(rows,"R-02","서기") == ["합격"]
    assert '136.717879' in (tmp_path/"events.jsonl").read_text()


@pytest.mark.parametrize("start,end,approval", [(43.2, 43.9, 51.), (51.5, 52., 52.2)])
def test_second_script_press(tmp_path, start, end, approval):
    from eye_level_arm.run import SCRIPT, episode_summary
    script = [*SCRIPT, (start, "button_on"), (end, "button_off")]
    if start == 51.5:
        # 대기 복귀 뒤 다시 맞춤을 승인해야 53초 단절도 이동 중에 시험한다.
        script.extend([(approval, "palm"), (52.4, "palm")])
    rows = run(tmp_path, sorted(script))
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    assert any(e["t"] == start and e.get("button") for e in events)
    assert any(e["t"] == end and e.get("button") is False for e in events)
    assert next(e["t"] for e in events if e["t"] >= start and e.get("state") == "S1") == approval
    if start == 51.5:
        assert next(e["t"] for e in events if e["t"] >= start and e.get("stopped")) == 51.788
        assert episode_summary(rows, 0, "test")["passed"] == 1
    assert verdict(rows, "R-11") == verdict(rows, "R-12") == ["합격"]


def test_second_stop_too_late(result, tmp_path):
    from eye_level_arm.run import episode_summary
    root, _ = result
    events = [json.loads(x) for x in (root/"events.jsonl").read_text().splitlines()]
    events.extend([dict(t=51.5, button=True, stopped=False), dict(t=52., button=False, stopped=False)])
    (tmp_path/"events.jsonl").write_text("".join(json.dumps(e)+"\n" for e in sorted(events, key=lambda e:e["t"])))
    with (root/"trace.csv").open() as f:
        trace = list(csv.DictReader(f))
    for row in trace:
        if 51.5 <= float(row["t"]) < 52:
            row["button"] = 1
    rows = score(trace, Scenario(), tmp_path)
    assert by_req(rows, "R-11")[0]["value"] == 2.288
    assert verdict(rows, "R-11") == verdict(rows, "R-12") == ["불합격"]
    assert episode_summary(rows, 0, "test")["passed"] == 0


@pytest.mark.parametrize("seed", [0, 100, 101, 102, 103, 104])
@pytest.mark.parametrize("target", ["sit", "stand"])
def test_recline_return(tmp_path, seed, target):
    import eye_level_arm.run as r
    script = r.SCRIPT[:3] + [(25., "to_"+target), (38., "end")]
    scene = Scenario(script, seed=seed)
    start = scene.changes[1][0]
    run(tmp_path, script, seed=seed)
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    plans = [e for e in events if e["t"] >= start and e.get("action") == "plan"]
    with (tmp_path/"trace.csv").open() as stream:
        trace = [x for x in csv.DictReader(stream) if float(x["t"]) >= start]
    settled = next(float(x["t"]) for x in trace if float(x["fraction"]) >= 1)
    if target == "sit":
        assert len(plans) == 1 and plans[0]["target"] == "measured"
        assert plans[0]["t"] == pytest.approx(settled + 1, abs=.100001)
    else:
        assert plans[0]["target"] == "stored"
        assert plans[0]["t"] > start + .1
    last = trace[-1]
    assert all(r.alignment_checks(float(last["dist_m"]), float(last["raw_err_mm"])+float(last["drop_mm"])))
    entry = r.first_stable_entry([float(x["t"]) for x in trace], [int(x["ok"]) for x in trace])
    assert entry is not None and r.within_deadline(round(entry - (start if target == "stand" else plans[0]["t"]), 6))


@pytest.mark.parametrize("next_pose", ["recline", "stand"])
def test_short_seated_pause(tmp_path, next_pose):
    import eye_level_arm.run as r
    # 26.5초에 앉은 높이에 닿고 0.5초만 머문다.
    run(tmp_path, r.SCRIPT[:3] + [(25., "to_sit"), (27., "to_"+next_pose), (33., "end")])
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    plans = [e for e in events if e["t"] >= 25 and e.get("action") == "plan"]
    if next_pose == "stand":
        assert plans[0]["target"] == "stored" and 27 < plans[0]["t"] < 27.5
    else:
        assert all(e["target"] != "stored" and e["t"] >= 29.5 for e in plans)


@pytest.mark.parametrize("seed,height", [(0, None), (100, None), (200, 150), (229, 185)])
def test_direct_standing(tmp_path, seed, height):
    import eye_level_arm.run as r
    script = r.SCRIPT[:2] + [(12., "to_stand"), (25., "end")]
    rows = run(tmp_path, script, seed=seed, height_cm=height)
    start = Scenario(script, seed=seed, height_cm=height).changes[0][0]
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    plans = [e for e in events if e["t"] >= start and e.get("plan") == "ok"]
    assert plans and plans[0]["t"] < start + Scenario(script, seed=seed, height_cm=height).durations[start]
    assert len(plans) == 1
    assert 50 <= plans[0]["drop_mm"] <= 150
    for req in ("R-01", "R-02", "R-03"):
        assert verdict(rows, req, "서기") == ["합격"]
    assert 0 < next(x["value"] for x in by_req(rows,"R-03") if "서기" in x["item"]) <= 6


@pytest.mark.parametrize("seed,height", [(i,None) for i in (0,100,101,102,103,104)] + [(200,150),(229,185)])
@pytest.mark.parametrize("poses", [("stand","sit"), ("recline","stand","recline"), ("recline","sit","stand")])
def test_six_transitions(tmp_path, poses, seed, height):
    import eye_level_arm.run as r
    script = r.SCRIPT[:2] + [(12.+13*i, "to_"+pose) for i,pose in enumerate(poses)]
    script.append((12.+13*len(poses), "end"))
    scene = Scenario(script, seed=seed, height_cm=height)
    run(tmp_path, script, seed=seed, height_cm=height)
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    with (tmp_path/"trace.csv").open() as stream:
        trace = list(csv.DictReader(stream))
    for (start, pose), (end, _) in zip(scene.changes, [*scene.changes[1:], script[-1]]):
        samples = [row for row in trace if start <= float(row["t"]) < end]
        plan = next(e for e in events if start <= e["t"] < end and e.get("action") == "plan")
        elapsed_from = start if pose == "stand" else plan["t"]
        last = samples[-1]
        assert all(r.alignment_checks(float(last["dist_m"]), float(last["raw_err_mm"])+float(last["drop_mm"])))
        entry = r.first_stable_entry([float(x["t"]) for x in samples], [int(x["ok"]) for x in samples])
        assert entry is not None and r.within_deadline(round(entry-elapsed_from, 6)), (pose, entry, elapsed_from)


@pytest.mark.parametrize("rise", [.02,.03,.04,.05])
def test_seated_stretch(tmp_path, monkeypatch, rise):
    import eye_level_arm.run as r
    eye, gaze = r.EYES["sit"]
    monkeypatch.setitem(r.EYES, "stand", ((0., eye[1], eye[2]+rise), gaze))
    monkeypatch.setattr(r, "STORED", Scenario(height_cm=170).stored)
    run(tmp_path, r.SCRIPT[:2]+[(12., "to_stand"), (15., "end")])
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    assert not any(e.get("target") == "stored" for e in events)


def test_aborted_rise(tmp_path):
    import eye_level_arm.run as r
    run(tmp_path, r.SCRIPT[:2]+[(12., "to_stand"), (13.6, "to_sit"), (25., "end")])
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    assert any(e.get("target") == "stored" and e["t"] < 13.6 for e in events)
    assert any(13.6 < e["t"] < 14.6 and e.get("stopped") for e in events)
    assert not any(13.6 < e["t"] < 16.1 and e.get("action") == "plan" for e in events)


def test_direct_drop_limit():
    from eye_level_arm.run import plan_move
    p = plan_move(np.zeros(6), (0, -.80789, 1.0171), (0, 1, 0))
    assert p.result == "ok" and p.drop_mm == 150
    assert plan_move(np.zeros(6), (0, -.80789, 1.025), (0, 1, 0)).result == "no_solution"


def test_standing_path_interior():
    from eye_level_arm.interfaces import MovePlan
    from eye_level_arm.run import panel, standing_path_clear
    a = np.radians([0, -60, 0, 0, 0, 0])
    eye = (0., *panel(np.zeros(6))[:2])
    far = (0., -2., 0.)
    p = MovePlan("ok", -a, q_from=a)
    assert all(np.linalg.norm(np.subtract(panel(q)[:2], eye[1:])) > .5 for q in (a, -a))
    assert standing_path_clear(p, (far, far))
    assert not standing_path_clear(p, (far, eye))
    assert not standing_path_clear(p, (eye, far))


@pytest.mark.parametrize("seed", [106, 113, 114, 123, 111, 117, 120, 122])
def test_direct_from_low_seated_eye(tmp_path, seed):
    from eye_level_arm.run import SIT_STAND
    rows = run(tmp_path, SIT_STAND, seed=seed)
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    assert len([e for e in events if e["t"] >= 11.7 and e.get("plan") == "ok"]) == 1
    with (tmp_path/"trace.csv").open() as f:
        assert min(float(row["dist_m"]) for row in csv.DictReader(f) if row["posture"] == "stand") >= .50
    if seed == 106:
        assert by_req(rows, "R-01")[-1]["value"] >= .51
    for req in ("R-01", "R-02", "R-14", "R-03"):
        assert verdict(rows, req, "서기") == ["합격"], (seed, req, by_req(rows, req))


@pytest.mark.parametrize("height,delta", [(169.5,0), (169.6,0), (170,15), (182,1), (184,13), (183.2,20), (167.39,20), (161.38,20), (185,5)])
def test_standing_height_offset(tmp_path, monkeypatch, height, delta):
    from eye_level_arm.run import SIT_STAND
    init = Scenario.__init__

    def shifted(self, *args, **kwargs):
        init(self, *args, **kwargs)
        self.offset["stand"][1] += delta/1000

    monkeypatch.setattr(Scenario, "__init__", shifted)
    rows = run(tmp_path, SIT_STAND, height_cm=height, logs=tmp_path)
    for req in ("R-01", "R-02", "R-03", "R-14"):
        assert verdict(rows, req, "서기") == ["합격"], by_req(rows, req)
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    assert sum(e.get("action") == "plan" and e["t"] >= 12 for e in events) == 1
    if height == 182:
        kept = next(e for e in events if e.get("kept"))
        with (tmp_path/"trace.csv").open() as f:
            trace = list(csv.DictReader(f))
        def replay():
            (tmp_path/"events.jsonl").write_text("".join(json.dumps(x)+"\n" for x in events))
            return verdict(score(trace, Scenario(SIT_STAND, height_cm=height), tmp_path), "R-02", "서기")
        for e in events:
            e["direct"] = False
        assert replay() == ["합격"]
        kept["goal_rad"][2] += .01
        assert replay() == ["불합격"]


@pytest.mark.parametrize("start", [12.4, 12.8, 13.6, 25.8, 26.6])
def test_rising_approach(tmp_path, monkeypatch, start):
    from eye_level_arm.run import SCRIPT
    eye, shoulder = Scenario.eye, Scenario.shoulder

    def advance(t):
        return .09 * np.clip((t-start)/.7, 0., 1.)

    def shifted(self, t):
        e, gaze = eye(self, t)
        return e + [0., advance(t), 0.], gaze

    monkeypatch.setattr(Scenario, "eye", shifted)
    monkeypatch.setattr(Scenario, "shoulder", lambda self,t: shoulder(self,t)+[advance(t),0.])
    onset = 12. if start < 25 else 25.
    script = SCRIPT[:2 if onset == 12 else 3] + [(onset,"to_stand"), (onset+13,"end")]
    run(tmp_path, script, logs=tmp_path)
    events = [json.loads(x) for x in (tmp_path/"events.jsonl").read_text().splitlines()]
    with (tmp_path/"trace.csv").open() as f:
        trace = list(csv.DictReader(f))
    assert any(e.get("target") == "stored" and onset <= e["t"] <= start for e in events)
    approach = next(float(x["t"]) for x in trace if float(x["t"]) > start and
                    (onset == 12 or float(x["eye_y"]) > -.80789+.022))
    stable = max(onset+1.5, start+.7)+1
    assert next(x["state"] for x in trace if float(x["t"]) == approach) == "S1"
    assert any(e.get("stopped") and approach <= e["t"] <= approach+1 for e in events)
    plans = [e["t"] for e in events if e.get("action") == "plan" and e["t"] >= approach]
    assert plans and plans[0] >= stable-1e-6
    assert all(x["action"] not in ("plan", "move") for x in trace if approach <= float(x["t"]) < stable-1e-6)


def archived_standing(name):
    from pathlib import Path
    from zipfile import ZipFile
    from eye_level_arm.run import SCRIPT

    origin, height, _, _ = name.split("_")
    start = 12 if origin == "sit" else 25
    script = SCRIPT[:2 if origin == "sit" else 3] + [(start, "to_stand"), (start+10, "end")]
    with ZipFile(Path(__file__).parents[2]/"logs/day13/k-recheck/standing"/name) as archive:
        events = [json.loads(line) for line in archive.read("events.jsonl").splitlines()]
        trace = list(csv.DictReader(archive.read("trace.csv").decode().splitlines()))
    return Scenario(script, height_cm=float(height)), trace, events


def correction_score(path, scene, trace, events):
    (path/"events.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
    return verdict(score(trace, scene, path), "R-02", "서기")


def test_archived_corrections(tmp_path):
    from pathlib import Path
    with (Path(__file__).parents[2]/"logs/day13/k-recheck/standing/results.csv").open(encoding="utf-8") as f:
        archives = [r["archive"] for r in csv.DictReader(f) if int(r["kept"])]
    assert len(archives) == 92
    for name in archives:
        assert correction_score(tmp_path, *archived_standing(name)) == ["합격"], name


def test_false_correction_after_replan(tmp_path):
    scene, trace, events = archived_standing("sit_170_0_30.zip")
    original = next(e for e in events if e["t"] == 14.972 and "plan" in e)
    fake = {k: original[k] for k in ("from_rad", "goal_rad", "gaze")}
    fake.update(t=15., kept=True, eye=[0., -.80789, .95818], drop_mm=94.897879)
    for r in trace:
        if float(r["t"]) > 15:
            error = float(r["raw_err_mm"]) + fake["drop_mm"]
            r.update(drop_mm=fake["drop_mm"], err_mm=round(error, 2),
                     ok=int(abs(error) <= 30 and .5 <= float(r["dist_m"]) <= .7))
    events.append(fake)
    events.sort(key=lambda e: e["t"])
    assert correction_score(tmp_path, scene, trace, events) == ["불합격"]


@pytest.mark.parametrize("change", ["duplicate", "hold", "cancel", "eye", "time", "target"])
def test_correction_requires_live_registration(tmp_path, change):
    scene, trace, events = archived_standing("sit_182_0_1.zip")
    assert correction_score(tmp_path, scene, trace, events) == ["합격"]
    event = next(e for e in events if e.get("kept"))
    if change == "duplicate":
        events.insert(events.index(event), event.copy())
    elif change in ("hold", "cancel"):
        events.insert(events.index(event), dict(t=14.4, action=change))
    elif change == "eye":
        event["eye"][1] += .002
    elif change == "time":
        event["t"] += .001
    else:
        next(e for e in events if e.get("target") == "stored")["target"] = None
    assert correction_score(tmp_path, scene, trace, events) == ["불합격"]
