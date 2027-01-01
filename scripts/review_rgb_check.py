"""Check only recorded evidence. No inference, model files or capture devices."""

import json
from pathlib import Path


def check(directory):
    def load(name):
        return json.loads((directory / (name + ".json")).read_text(encoding="utf8"))

    for name, total, face, both in [
        ("game", 478, 0, 318),
        ("news", 487, 0, 3),
        ("squat", 282, 1, 282),
        ("abc", 511, 503, 511),
        ("cafe", 106, 93, 106),
        ("coffee", 44, 0, 0),
    ]:
        d = load(name)
        rows = d["rows"]
        assert len(rows) == total
        assert all(x["t"] < y["t"] for x, y in zip(rows, rows[1:]))
        assert sum(x["face"] == 1 for x in rows) == face
        for key, expected in [
            ("iris", face),
            ("joint", face),
            ("both", both),
            ("L", both),
            ("R", both),
        ]:
            assert sum(x[key] for x in rows) == d["counts"][key] == expected
        assert all(
            x["joint"] == (x["face"] == 1 and x["pose"] == 1 and x["L"] and x["R"])
            for x in rows
        )
        assert d["counts"]["rgb_metric_target"] == 0
        print(name, total, face, both, d["sha256"])

    cup = [x for x in load("cafe")["rows"] if 4.6 <= x["t"] < 7.3]
    assert len(cup) == 27 and sum(bool(x["hands"]) for x in cup) == 26
    assert [round(x["t"], 3) for x in cup if x["stop"]] == [4.838]
    for a, b, label, n, count in [
        (10.8, 14.8, "Open_Palm", 40, 39),
        (17.3, 20.4, "Closed_Fist", 31, 30),
        (30.9, 31.9, "Closed_Fist", 10, 0),
    ]:
        base, roi = [
            [x for x in load(k)["rows"] if a <= x["t"] < b] for k in ("game", "hand")
        ]
        assert [x["t"] for x in base] == [x["t"] for x in roi] and len(base) == n
        assert not any(h[0] == label for x in base for h in x["hands"])
        assert sum(any(h["label"] == label for h in x["hands"]) for x in roi) == count
        print(label, a, b, count, n)

    for key, event, stop, travel in [
        ("palm", 5.36, 5.784, 16.26),
        ("moving", 1.402, 1.722, 4.31),
        ("second_palm", 5.118, 5.546, 16.89),
    ]:
        d = load("sync")[key]
        assert (
            next(e for e in load("native")[key]["events"] if e[1] == "S9")[3]
            == "timeout"
        )
        assert next(e for e in d["events"] if e[1] == "S9") == [
            event,
            "S9",
            "hold",
            "clear",
            False,
            True,
        ]
        assert len(d["requests"]) == 1 and d["requests"][0]["started"] < event < stop
        assert (
            d["speed_at_request"] > 0.5
            and round(d["stop"], 3) == stop
            and round(d["after_mm"], 2) == travel
        )
        src = next(
            x for x in load("native")["rows"] if x["t"] >= d["start"] and x["stop"]
        )
        assert 0 <= round(event - (src["t"] - d["start"] + 1.24), 8) < 0.002
        print(key, src["t"], event, stop, travel)
    assert sum(x["target"] for x in load("mixed")["rows"]) == 20
    assert round(load("mixed")["actual_minus_nominal_mm"][0], 2) == -41.95
    assert round(load("eye")["alignment"][1], 2) == 8.50
    print("ok")


if __name__ == "__main__":
    import sys

    check(Path(sys.argv[1]))
