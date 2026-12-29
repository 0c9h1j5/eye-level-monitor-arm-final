"""11일차 채점을 유지하고 별도 폴더에 표본 거리와 원자료를 모은다."""
import argparse
import csv
import json
import tempfile
import zipfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

from eye_level_arm.run import CFG, SIT_STAND, Scenario, run, score, episode_summary, alignment_checks
from eval_gap import measure


def save(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def episode(seed, out, *, day13=False, sit_stand=False):
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        low,high = CFG["standing"]["height_range_cm"]
        height = low+(high-low)*(seed-200)/29 if day13 and 200 <= seed <= 229 else None
        script = SIT_STAND if sit_stand else None
        scene = Scenario(script, seed=seed, height_cm=height)
        scores = run(folder, script, seed=seed, logs=folder, height_cm=height)
        with (folder/"results.csv").open(encoding="utf-8") as f:
            row = next(csv.DictReader(f))
        with (folder/"trace.csv").open(encoding="utf-8") as f:
            trace = list(csv.DictReader(f))
            gaps, samples = measure(trace, scene.scale, end_s=scene.end_t)
        if day13:
            stand = [x for x in trace if x["posture"] == "stand"]
            row.update(height_cm=height, drop_mm=stand[-1]["drop_mm"], raw_mm=stand[-1]["raw_err_mm"])
            if sit_stand:
                start = scene.changes[0][0]
                events = [json.loads(x) for x in (folder/"events.jsonl").read_text(encoding="utf-8").splitlines()]
                plans = [e for e in events if e["t"] >= start and e.get("plan") == "ok"]
                row.update(start_s=start, plan_s=plans[0]["t"] if plans else "", plan_count=len(plans),
                           min_eye_m=min(float(x["dist_m"]) for x in stand))
            for baseline in (0, 50):
                dest = folder / str(baseline)
                dest.mkdir()
                (dest/"events.jsonl").write_bytes((folder/"events.jsonl").read_bytes())
                for x in stand:
                    x["err_mm"] = float(x["raw_err_mm"])+baseline
                    x["ok"] = int(all(alignment_checks(float(x["dist_m"]),x["err_mm"])))
                old = episode_summary(score(trace, scene, dest, fixed_drop=baseline), seed, row["revision"], sit_stand=sit_stand)
                row[f"passed_{baseline}mm"] = old["passed"]
                row[f"entry_{baseline}mm"] = old["stand_entry_s"]
                row[f"failed_{baseline}mm"] = old["failed"]
        save(folder/"gaps.csv", samples)
        with zipfile.ZipFile(out/f"run_{seed}.zip", "x", zipfile.ZIP_DEFLATED) as archive:
            for name in (f"run_{seed}.csv", "trace.csv", "score.csv", "events.jsonl", "gaps.csv"):
                archive.write(folder/name, name)
            if day13:
                for baseline in (0, 50):
                    archive.write(folder/str(baseline)/"score.csv",f"score_{baseline}mm.csv")
        for req in row["scored_requirements"].split("|"):
            values = [r["verdict"] for r in scores if r["requirement"] == req]
            row[req] = ("불합격" if "불합격" in values else "합격" if values and
                        all(v in ("합격", "참고") for v in values) else "미판정")
        row.update(gaps)
        for key in ("item", "person"):
            row[key+"_sample_pass"] = int(not (gaps[key+"_violation"] or gaps[key+"_contacts"]))
        row["passed_with_samples"] = int(row["passed"]) * row["item_sample_pass"] * row["person_sample_pass"]
        return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path("logs/eval_v09"))
    ap.add_argument("--seed", type=int, help="한 판만 별도 재현")
    ap.add_argument("--jobs", type=int, choices=range(1, 5), default=4)
    ap.add_argument("--day13", action="store_true", help="기존 30판과 키 균등 격자 30판을 새 폴더에 평가")
    ap.add_argument("--sit-stand", action="store_true", help="13일차와 같은 시드로 앉기에서 바로 서는 25초 대본")
    a = ap.parse_args()
    if a.sit_stand and not a.day13:
        ap.error("--sit-stand requires --day13")
    if a.day13 and a.out == Path("logs/eval_v09"):
        ap.error("--day13 requires a separate --out")
    seeds = [*range(100,130), *range(200,230)] if a.day13 else range(100,130)
    a.out.mkdir(parents=True, exist_ok=False)
    if a.seed is None:
        with ProcessPoolExecutor(a.jobs) as pool:
            rows = list(pool.map(partial(episode, out=a.out, day13=a.day13, sit_stand=a.sit_stand), seeds))
    else:
        rows = [episode(a.seed, a.out, day13=a.day13, sit_stand=a.sit_stand)]
    save(a.out/"results.csv", rows)
    for key in rows[0]["scored_requirements"].split("|") + [
            "passed", "item_sample_pass", "person_sample_pass", "passed_with_samples", "failed"]:
        print(key, dict(Counter(r[key] for r in rows)))


if __name__ == "__main__":
    main()
