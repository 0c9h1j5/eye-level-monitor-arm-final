"""Independent log checks for the review. The checker never writes controller inputs."""

import csv
import json
import zipfile
from pathlib import Path

import numpy as np


def read_csv(path):
    with path.open(encoding="utf8") as source:
        return list(csv.DictReader(source))


def clearance(value, required):
    if value is None or not np.isfinite(value):
        return "unmeasured"
    if value <= 0:
        return "indeterminate"
    return "below_margin" if value < required else "margin_met"


def audit(folder=Path("results")):
    summary = {}
    for name in ("basic", "stand"):
        path = folder / name
        rows = read_csv(path / "results.csv")
        assert len(rows) == 60
        assert {int(r["seed"]) for r in rows} == set(range(100, 130)) | set(
            range(200, 230)
        )
        for r in rows:
            with zipfile.ZipFile(path / f"run_{r['seed']}.zip") as archive:
                assert archive.testzip() is None
                scores = list(
                    csv.DictReader(
                        archive.read("score.csv").decode("utf8").splitlines()
                    )
                )
                assert scores
                judged = set(r["scored_requirements"].split("|"))
                group = [s for s in scores if s["requirement"] in judged]
                assert {s["requirement"] for s in group} == judged
                passed = all(s["verdict"] in ("합격", "참고") for s in group)
                assert passed == bool(int(r["passed"]))
        summary[name] = {
            field: sum(int(row[field]) for row in rows)
            for field in ("passed", "passed_0mm", "passed_50mm", "passed_with_samples")
        }
        summary[name]["latest_stand_entry_s"] = max(
            float(row["stand_entry_s"]) for row in rows if row["stand_entry_s"]
        )
    trial = json.loads((folder / "review.json").read_text())
    assert len(trial["runs"]) == 6
    summary["clearance"] = {}
    for r in [*trial["runs"], trial["independent"], *trial["veto"]]:
        summary["clearance"][r["case"] + ("_fast" if r["fast"] else "")] = dict(
            person=clearance(r["person_mm"], 50),
            item=clearance(
                None if r["case"] in ("old", "missing") else r["gap_mm"], 40
            ),
        )
        assert r["start"] is not None and r["total_mm"] > 0
        if r["case"] == "clean":
            assert r["entry_s"] is not None and r["command"] is None
        else:
            assert r["onset"] <= r["command"] < r["stopped"] <= r["command"] + 1
            assert r["restarted"] is False and not r["new_move_command"]
            assert np.isfinite([r["drift_deg"], r["drift_mm"]]).all()
            assert np.isclose(r["pre_mm"] + r["braking_mm"], r["extra_mm"])
    summary["all_margins_verified"] = all(
        status == "margin_met"
        for pair in summary["clearance"].values()
        for status in pair.values()
    )
    retreat = [r for r in trial["retreat"] if float(r["t"]) >= 25]
    stopped = next(r for r in retreat if r["stopped"] == "1")
    summary["j2_change_deg"] = [
        float(b["q2_deg"]) - float(a["q2_deg"])
        for a, b in [(retreat[0], stopped), (stopped, retreat[-1])]
    ]
    assert retreat[0]["action"] == "hold" and retreat[0]["stopped"] == "0"
    assert float(stopped["t"]) == 25.1 and all(
        abs(v) > 1e-4 for v in summary["j2_change_deg"]
    )
    assert len(trial["veto"]) == 2
    for slow, fast in zip([trial["runs"][3], trial["independent"]], trial["veto"]):
        assert slow["case"] == fast["case"] and slow["onset"] == fast["onset"]
        assert fast["command"] < slow["command"] and fast["extra_mm"] < slow["extra_mm"]
        for r in (slow, fast):
            assert r["pre_gap_mm"] == r["braking_gap_mm"] == 0
    assert summary["all_margins_verified"] is False
    actions = json.loads((folder / "actions.json").read_text())
    samples = {r["sample"]: r for r in actions}
    assert len(samples) == 6
    assert samples["cup.jpg"]["false_stop"] is None
    typing = samples["typing.webm"]
    assert typing["previous_stop"] and typing["false_stop"] is False
    summary["actions"] = {}
    for split in ("regression", "independent"):
        group = [r for r in actions if r["split"] == split]
        assert group
        summary["actions"][split] = {
            rule: dict(
                missed=sum(r["label"] == "fist" and not r[rule] for r in group),
                false_stops=sum(
                    r["label"] != "fist" and r[rule] is True for r in group
                ),
                unseen=sum(r[rule] is None for r in group),
            )
            for rule in ("base_stop", "previous_stop", "fused_stop")
        }
        stats = summary["actions"][split]
        assert stats["fused_stop"]["missed"] <= stats["previous_stop"]["missed"]
    for row in trial["servo"]:
        assert np.isfinite(row["peak_nm"]).all()
    summary["recline_min_m"] = min(trial["recline"].values())
    summary["retreat_at_deadline"] = next(
        r for r in trial["retreat"] if float(r["t"]) == 25
    )
    return summary


if __name__ == "__main__":
    report = audit()
    print(report)
    Path("results/audit.json").write_text(json.dumps(report, indent=2))
