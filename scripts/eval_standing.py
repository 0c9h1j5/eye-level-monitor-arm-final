"""등록한 선 눈과 실제 선 눈의 차이를 바꾸어 전환과 간격을 기록한다."""
import argparse
import csv
import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter
from unittest.mock import patch
from zipfile import ZipFile, ZIP_DEFLATED

import eye_level_arm.run as runner
from eval_gap import measure
from eval30 import save


def cases():
    for origin, step in (("sit", 1), ("recline", 2.5)):
        for i in range(int(35/step)+1):
            for dz in (-20, -10, 0, 1, 10, 20):
                yield origin, 150+i*step, 0, dz
    for height in range(150, 186, 5):
        for dy, dz in ((0,-40), (0,-30), (0,30), (0,40), (-40,0), (40,0)):
            yield "sit", height, dy, dz
    yield "recline", 150, 20, -20


def episode(args):
    folder, (origin, height, dy, dz) = args
    start = 12 if origin == "sit" else 25
    script = runner.SCRIPT[:2 if origin == "sit" else 3] + [(start,"to_stand"), (start+10,"end")]
    init, plan = runner.Scenario.__init__, runner.plan_move
    times = []

    def shifted(self, *args, **kwargs):
        init(self, *args, **kwargs)
        self.offset["stand"] += [dy/1000, dz/1000]

    def timed(*args, **kwargs):
        before = perf_counter()
        result = plan(*args, **kwargs)
        if args[1][2] >= runner.CFG["standing"]["eye_min_m"] and args[2][2] <= 0:
            times.append((perf_counter()-before)*1000)
        return result

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)
        with patch.object(runner.Scenario, "__init__", shifted), patch.object(runner, "plan_move", timed):
            scene = runner.Scenario(script, height_cm=height)
            scores = runner.run(path, script, height_cm=height)
        with (path/"trace.csv").open(encoding="utf-8") as f:
            trace = list(csv.DictReader(f))
        gaps, samples = measure(trace, scene.scale, end_s=start+10)
        save(path/"gaps.csv", samples)
        events = [json.loads(x) for x in (path/"events.jsonl").read_text(encoding="utf-8").splitlines()]
        plans = [e for e in events if e["t"] >= start and "plan" in e]
        values = {r["requirement"]: r for r in scores if "서기(" in r["item"]}
        refusal = next((p["reason"] for p in plans if p["plan"] != "ok"), "")
        name = f"{origin}_{height}_{dy}_{dz}.zip"
        with ZipFile(folder/name,"x", ZIP_DEFLATED) as archive:
            for f in ("trace.csv","score.csv","events.jsonl","gaps.csv"):
                archive.write(path/f, f)
        return dict(origin=origin, height_cm=height, dy_mm=dy, dz_mm=dz, refusal=refusal,
                    plans=len(plans), kept=sum(bool(e.get("kept")) for e in events),
                    entry_s=values["R-03"]["value"], drop_mm=trace[-1]["drop_mm"],
                    error_mm=values["R-02"]["value"], distance_m=values["R-01"]["value"],
                    tilt_deg=values["R-14"]["value"], max_plan_ms=max(times, default=None),
                    archive=name, **{k:v["verdict"] for k,v in values.items()}, **gaps)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--jobs", type=int, choices=range(1,5), default=1)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(episode, ((args.out,c) for c in cases())))
    save(args.out/"results.csv", rows)
    print(len(rows), "판", sum(bool(x["refusal"]) for x in rows), "거부")
