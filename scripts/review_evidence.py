"""Audit exported closeout traces on Windows, independent of FSM/solver imports."""

import argparse
import csv
import json
import math
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED


def read(file):
    with file.open(encoding="utf8", newline="") as f:
        return list(csv.DictReader(f))


def peak(row, key):
    return max(abs(float(row[key + str(i)])) for i in range(1, 7))


def error(row):
    return max(
        abs(float(row["q_deg" + str(i)]) - float(row["goal_deg" + str(i)]))
        for i in range(1, 7)
    )


def audit(folder):
    summary = json.loads((folder / "retries.json").read_text())
    assert [r["case"] for r in summary] == ["blocked", "stale"]
    chart = []
    for r in summary:
        name = r["case"]
        rows = read(folder / (name + ".csv"))
        assert len(rows) == 4751
        assert all(float(x["t_s"]) == i / 500 for i, x in enumerate(rows))
        assert all(x["action"] not in ("move", "retreat") for x in rows[:2700])
        assert all(
            x["state"] == "S10" and x["action"] == "retreat" for x in rows[2700:3700]
        )
        held = rows[3700:]
        assert all(
            x["state"] == "S1"
            and x["action"] == "hold"
            and x["started"] == x["busy"] == "False"
            for x in held
        )
        assert all(
            abs(float(x[f"command_deg{i}"]) - float(x[f"goal_deg{i}"])) < 1e-9
            for x in held
            for i in range(1, 7)
        )
        first = next(i for i, x in enumerate(held) if peak(x, "vel_deg_s") < 0.5)
        assert 0 < first <= len(held) - 501
        assert float(held[first]["t_s"]) == r["stopped"]["t"]
        assert all(peak(x, "vel_deg_s") < 0.5 and error(x) < 0.5 for x in held[first:])
        assert (
            abs(float(rows[-1]["y_mm"]) - float(rows[2700]["y_mm"]) - r["goal_dy_mm"])
            < 1
        )
        path = sum(
            math.dist(
                [float(a[k + "_mm"]) for k in "xyz"],
                [float(b[k + "_mm"]) for k in "xyz"],
            )
            for a, b in zip(held[first:], held[first + 1 :])
        )
        assert abs(path - r["after_stop_mm"]) < 1e-8
        trace = [
            [float(x["t_s"]), peak(x, "vel_deg_s"), error(x), float(x["y_mm"])]
            for x in rows[2700:]
        ]
        if not chart:
            chart = trace
        else:
            assert trace == chart
        print(
            name, "held samples", len(held) - first, "path after threshold (mm)", path
        )
    raw = json.loads((folder / "intrusions.json").read_text())
    assert len(raw) == 4
    for item in raw:
        label = item["case"] + ("_fast" if item["fast"] else "_main")
        points = read(folder / (label + ".csv"))
        assert len(points) == item["present"]["count"]
        assert all(
            float(p["t_s"]) == (round(item["onset"] * 500) + k) / 500
            for k, p in enumerate(points)
        )
        assert float(points[-1]["t_s"]) == 2.398
        assert all(
            abs(float(p["box_y_m"]) - item["item"][1][1]) < 1e-12 for p in points
        )
        for phase, lo, hi in [
            ("pre", item["onset"], item["command"]),
            ("braking", item["command"], item["stopped"]),
            ("present", item["onset"], 2.398),
        ]:
            subset = [p for p in points if lo <= float(p["t_s"]) <= hi]
            assert min(float(p["gap_mm"]) for p in subset) == item[phase]["min_mm"]
            assert (
                sum(float(p["sat_mm"]) < -1e-5 for p in subset)
                == item[phase]["overlap_samples"]
            )
        print(
            label,
            "samples",
            len(points),
            "overlaps",
            item["present"]["overlap_samples"],
        )
    (folder / "chart.json").write_text(json.dumps(chart[::5], separators=(",", ":")))
    with ZipFile(folder / "traces.zip", "x", compression=ZIP_DEFLATED) as z:
        for p in sorted(folder.glob("*.csv")):
            z.write(p, p.name)
    with ZipFile(folder / "traces.zip") as z:
        assert len(z.namelist()) == 6 and z.testzip() is None


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    audit(parser.parse_args().folder)
