"""Audit CLI outputs only. No access to actor coordinates or gesture labels in replay."""

import json
import sys
from pathlib import Path

import numpy as np


def check(folder):
    cases = {
        "alert": "depth_veto",
        "combined": "depth_veto",
        "approach": "approach",
        "head": "head",
        "shoulder": "shoulder",
        "tail": "approach",
        "lean_tail": "shoulder",
        "rise": None,
    }
    reports = {}
    for name, cause in cases.items():
        d = json.loads((folder / f"{name}.json").read_text(encoding="utf8"))
        motion = d["motion"]
        assert all(a["t"] < b["t"] for a, b in zip(motion, motion[1:]))
        assert d["plans"][0]["started"] > d["plans"][0]["t"]
        if name == "rise":
            assert d["registration"]["frame"] == 0
            p = d["plans"][1]
            assert p["target"] == "stored" and p["started"] > p["t"]
            assert max(abs(np.subtract(d["q_deg"], p["goal_deg"]))) < 0.05
            before = next(m for m in reversed(motion) if m["t"] < p["started"])
            assert (
                np.linalg.norm(
                    np.subtract(motion[-1]["center_mm"], before["center_mm"])
                )
                > 1
            )
            samples = [
                m
                for m in motion
                if m["t"] >= before["t"] - 0.1 and round(100 * m["t"]) % 10 == 0
            ]
        else:
            b = d["brakes"][0]
            assert b["cause"] == cause and b["speed_deg_s"] > 0.5, (name, b)
            assert b["warning"] == (cause == "shoulder")
            assert b["finishing"] == name.endswith("tail"), (name, b)
            assert b["command"] < b["stopped"] <= b["command"] + 1
            assert b["travel_mm"] > 0 and b["joint_delta_deg"] > 0
            samples = [
                m for m in motion if b["command"] - 0.1 <= m["t"] <= b["stopped"] + 0.5
            ]
            assert any(
                m["peak_deg_s"] > 0.5 and m["t"] <= b["command"] for m in samples
            )
            assert max(m["peak_deg_s"] for m in samples if m["t"] >= b["stopped"]) < 0.5
            assert np.ptp([m["q_deg"] for m in samples], axis=0).max() > 0.01
            assert np.ptp([m["center_mm"] for m in samples], axis=0).max() > 0.01
            if name in ("alert", "combined"):
                assert (
                    b["command"] == d["alerts"][0]["receipt"] and d["alerts"][0]["veto"]
                )
                assert len(d["plans"]) == (2 if name == "combined" else 1)
                if name == "combined":
                    assert d["plans"][1]["target"] == "stored"
                    assert d["plans"][1]["started"] < b["command"]
            if name == "approach":
                assert d["plans"][1]["t"] >= b["command"] + 1
        reports[name] = {**d, "motion": samples}
    return reports


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    result = check(folder)
    (folder / "feedback.json").write_text(json.dumps(result, indent=2))
    print("Checked", list(result))
