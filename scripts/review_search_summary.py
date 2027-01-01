"""Summarize saved D23 numeric logs without rerunning inference or changing thresholds."""

import json
import csv
import sys
from pathlib import Path

root = Path(sys.argv[1])


def read(name):
    return json.loads((root / (name + ".json")).read_text())


def fmt(x):
    return "" if x is None else round(x, 4)


with (root / "comparison.csv").open("w", encoding="utf8", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        "section method sample n seen open closed multiple approval_frames stop_frames idle_approvals idle_move first_signal_video request stop input_to_request input_to_stop mm_input mm_request calls p50_ms p95_ms max_ms".split()
    )
    for group in read("pre")["windows"].values():
        for name in group:
            for method, d in read(name).items():
                for key in ("all", "sample"):
                    rows = [r for r in d["rows"] if key == "all" or r["sample"]]
                    if not rows:
                        continue
                    line = [
                        name,
                        method,
                        key,
                        *(
                            d[key][field]
                            for field in (
                                "n",
                                "seen",
                                "open",
                                "closed",
                                "multi",
                                "approval",
                                "stop",
                            )
                        ),
                    ]
                    if key == "all":
                        idle = d.get("idle")
                        armed = d.get("armed", {})
                        line.extend(
                            [
                                sum(bool(e[4]) for e in idle["events"]) if idle else "",
                                int(idle["move"]) if idle else "",
                                fmt(next((r["t"] for r in rows if r["stop"]), None)),
                            ]
                        )
                        for metric, origin in [
                            ("request", 0),
                            ("stop", 0),
                            ("request", 1.2),
                            ("stop", 1.2),
                            ("from_input", 0),
                            ("from_request", 0),
                        ]:
                            val = armed.get(metric) if armed.get("signal") else None
                            if val is not None:
                                val -= origin
                            line.append(fmt(val))
                        line.extend([d["calls"], *map(fmt, d["cost"])])
                    w.writerow(line)
