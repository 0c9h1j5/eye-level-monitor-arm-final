"""11일차 채점을 유지하고 별도 폴더에 표본 거리와 원자료를 모은다."""
import argparse
import csv
import tempfile
import zipfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

from eye_level_arm.run import run
from eval_gap import measure


def save(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def episode(seed, out):
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        scores = run(folder, seed=seed, logs=folder)
        with (folder/"results.csv").open(encoding="utf-8") as f:
            row = next(csv.DictReader(f))
        with (folder/"trace.csv").open(encoding="utf-8") as f:
            gaps, samples = measure(csv.DictReader(f))
        save(folder/"gaps.csv", samples)
        with zipfile.ZipFile(out/f"run_{seed}.zip", "x", zipfile.ZIP_DEFLATED) as archive:
            for name in (f"run_{seed}.csv", "trace.csv", "score.csv", "events.jsonl", "gaps.csv"):
                archive.write(folder/name, name)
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
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    if a.seed is None:
        with ProcessPoolExecutor(a.jobs) as pool:
            rows = list(pool.map(partial(episode, out=a.out), range(100, 130)))
    else:
        rows = [episode(a.seed, a.out)]
    save(a.out/"results.csv", rows)
    for key in rows[0]["scored_requirements"].split("|") + [
            "passed", "item_sample_pass", "person_sample_pass", "passed_with_samples", "failed"]:
        print(key, dict(Counter(r[key] for r in rows)))


if __name__ == "__main__":
    main()
