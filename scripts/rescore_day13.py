"""보관 60판의 추적·사건 기록을 수정하지 않고 적응·고정 기준으로 다시 채점한다."""
import argparse
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from eye_level_arm.run import Scenario, alignment_checks, episode_summary, score
from eval30 import save


def rescore(source):
    with (source/"results.csv").open() as f:
        for row in csv.DictReader(f):
            seed = int(row["seed"])
            scene = Scenario(seed=seed, height_cm=float(row["height_cm"]) if row["height_cm"] else None)
            result = {"seed": seed}
            with ZipFile(source/f"run_{seed}.zip") as archive, TemporaryDirectory() as folder:
                folder = Path(folder)
                (folder/"events.jsonl").write_bytes(archive.read("events.jsonl"))
                for baseline in (None, 0, 50):
                    trace = list(csv.DictReader(archive.read("trace.csv").decode().splitlines()))
                    if baseline is not None:
                        for x in trace:
                            if x["posture"] == "stand":
                                x["err_mm"] = float(x["raw_err_mm"])+baseline
                                x["ok"] = int(all(alignment_checks(float(x["dist_m"]), x["err_mm"])))
                    rows = score(trace, scene, folder, fixed_drop=baseline)
                    summary = episode_summary(rows, seed, row["revision"])
                    suffix = "" if baseline is None else f"_{baseline}mm"
                    for key in ("passed", "failed", "stand_entry_s"):
                        result[key+suffix] = summary[key]
            yield result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    save(args.out, list(rescore(args.source)))
