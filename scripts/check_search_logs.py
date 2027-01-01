"""Check archived D23 metadata, counts and D22 overlap. No model inference."""

from pathlib import Path
import json
import hashlib

logs = Path("logs/v110")
root = logs / "search"


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


pre = read(root / "pre.json")
previous = read(logs / "rgb/manifest.json")["sha256"]
previous["results/assets/typing.webm"] = (
    "bbc9fe9db38e455523893f29d0df74272c1ae70eccafcd60996fea3d906313f0"
)
assert pre["revision"] == "f82e12272fa5be6a9de37d6fea865f3bcaae90d0"
for path, sha in pre["sha256"].items():
    if path.startswith("results/assets/"):
        assert sha == previous[path], path
    else:
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest() == sha, path
print("verified sha256", len(pre["sha256"]))
for file, windows in pre["windows"].items():
    for name, (start, end) in windows.items():
        results = read(root / (name + ".json"))
        ts = [r["t"] for r in results["full"]["rows"]]
        assert ts == sorted(set(ts)) and start <= min(ts) <= max(ts) < end
        for mode, d in results.items():
            assert [r["t"] for r in d["rows"]] == ts
            for key in ("all", "sample"):
                rows = [r for r in d["rows"] if key == "all" or r["sample"]]
                assert d[key] == dict(
                    n=len(rows),
                    seen=sum(bool(r["hands"]) for r in rows),
                    open=sum(
                        any(h["label"] in ["Open_Palm", "proposal"] for h in r["hands"])
                        for r in rows
                    ),
                    closed=sum(
                        any(h["label"] == "Closed_Fist" for h in r["hands"])
                        for r in rows
                    ),
                    multi=sum(len(r["hands"]) > 1 for r in rows),
                    approval=sum(r["palm"] for r in rows),
                    stop=sum(r["stop"] for r in rows),
                )
            if mode == "auto":
                assert all(
                    not r["palm"] or (r["primary"] == len(r["hands"]) == 1)
                    for r in d["rows"]
                )
                assert all(
                    r["stop"]
                    for r in d["rows"]
                    if any(
                        h["label"] == "Closed_Fist"
                        and (h["score"] >= 0.45 or not h["extended"])
                        for h in r["hands"]
                    )
                )
            if (
                mode == "full"
                and name != "typing"
                or mode == "fixed"
                and file == "game.webm"
            ):
                src = "hand" if mode == "fixed" else Path(file).stem
                old = [
                    r
                    for r in read(logs / ("rgb/" + src + ".json"))["rows"]
                    if start <= r["t"] < end
                ]
                assert len(rows) == len(old), (name, mode)
                for x, y in zip(rows, old):
                    assert abs(x["t"] - y["t"]) < 1e-6
                    assert [a["label"] for a in x["hands"]] == [
                        a["label"] if mode == "fixed" else a[0] for a in y["hands"]
                    ], (name, mode, x["t"])
        print(name, len(ts), "ok")
