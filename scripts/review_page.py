"""Build the data file from aggregate reports, without any video or face inputs."""

import json
from pathlib import Path

root = Path("logs/v110")
report = {}
for name in ("review", "composite", "actions", "audit"):
    payload = json.loads((root / f"{name}.json").read_text(encoding="utf8"))
    if name == "review":
        payload = {k: payload[k] for k in ("runs", "servo", "recline", "independent", "veto")}
    elif name == "composite":
        payload = {"loop": {k: payload["loop"][k] for k in ("motion", "stopped", "stop_command")}}
    report[name] = payload
retry = []
for line in (root / "retry/final.txt").read_text(encoding="utf8").splitlines():
    if line.startswith("feedback "):
        _, t, speed, j2, center_y = line.split()
        retry.append([float(t), float(speed)])
assert [t for t, _ in retry] == [ms / 1000 for ms in range(5100, 5301, 2)]
report["retry"] = retry
Path("docs/review/data.js").write_text(
    "const data = " + json.dumps(report, separators=(",", ":")) + ";\n", encoding="utf8"
)
