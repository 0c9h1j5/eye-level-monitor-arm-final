"""Inline the local result tables and figures. No external media, model, or network calls."""

import json
from pathlib import Path

BASE = Path("docs/review")
DEST = Path("docs/closeout")
LOG = Path("logs/v110/closeout")


def build():
    data = json.loads(
        (BASE / "data.js")
        .read_text(encoding="utf8")
        .split(" = ", 1)[1]
        .strip()
        .rstrip(";")
    )
    regression = LOG / "regression"
    comparison = json.loads((regression / "comparison.json").read_text(encoding="utf8"))
    assert comparison["execution"]["revision"].startswith("3f54517")
    assert (
        comparison["identical_cases_and_outcomes"]
        and comparison["pytest"]["tests"] == "907"
    )
    assert comparison["execution"]["exit"] == dict(basic=0, stand=0, pytest=0)
    assert comparison["audit_exit"] == 0
    audit = json.loads((regression / "audit.json").read_text(encoding="utf8"))
    for group in ("basic", "stand"):
        assert comparison[group]["identical_csv"] and audit[group]["passed"] == 60
        files = comparison[group]["archives"]
        assert len(files) == 60 and all(
            not v["changed_members"] and v["bad_member"] is None for v in files.values()
        )
    data["audit"] = {k: audit[k] for k in ("basic", "stand")}
    data["retry"] = []
    for line in (LOG / "selected.txt").read_text(encoding="utf8").splitlines():
        if line.startswith("feedback "):
            _, t, v, *_ = line.split()
            data["retry"].append([float(t), float(v)])
    assert len(data["retry"]) == 101
    assert next(t for t, v in data["retry"] if v < 0.5) == 5.194
    for key in ("chart", "intrusions", "retries"):
        data[key] = json.loads((LOG / (key + ".json")).read_text(encoding="utf8"))
    css = (BASE / "style.css").read_text(encoding="utf8") + (
        DEST / "source/extra.css"
    ).read_text(encoding="utf8")
    js = "const data = " + json.dumps(data, separators=(",", ":")) + ";\n"
    js += (BASE / "charts.js").read_text(encoding="utf8") + (
        DEST / "source/extra.js"
    ).read_text(encoding="utf8")
    for stem in ("results", "slides"):
        template = (DEST / ("source/" + stem + ".html")).read_text(encoding="utf8")
        html = template.replace("<!--CSS-->", f"<style>{css}</style>").replace(
            "<!--JS-->", f"<script>{js}</script>"
        )
        assert "<link" not in html and " src=" not in html and "http://" not in html
        (DEST / (stem + ".html")).write_text(html, encoding="utf8")


if __name__ == "__main__":
    build()
