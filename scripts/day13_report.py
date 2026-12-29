"""uv run python scripts/day13_report.py [폴더]. 모든 판과 5 cm 단위 키 구간별 집계."""
from pathlib import Path
import csv
import io
import sys
import zipfile

folder = Path(sys.argv[1] if len(sys.argv)>1 else "logs/day13/episodes")
rows = list(csv.DictReader((folder/"results.csv").open()))
assert [int(r["seed"]) for r in rows] == [*range(100,130),*range(200,230)]
print("revision", sorted(set(r["revision"] for r in rows)))
print("group n old fixed50 adaptive with_gaps lowered lowered_pass failed")
def group(label, subset):
    lowered = [r for r in subset if float(r["drop_mm"]) > 50]
    print(label,len(subset),*(sum(int(r[k]) for r in subset) for k in
          ("passed_0mm","passed_50mm","passed","passed_with_samples")),
          len(lowered),sum(int(r["passed"]) for r in lowered),
          [r["seed"] for r in subset if not int(r["passed"])])
for label,rs in (("100-129",rows[:30]),("200-229",rows[30:])):
    group(label,rs)
    print("min item/person mm, max torque, item warnings",
          min(float(r["item_mm"]) for r in rs),min(float(r["person_mm"]) for r in rs),
          max(float(r["torque_ratio"]) for r in rs),sum(int(r["item_warnings"]) for r in rs))
for low in range(150,185,5):
    group(low,[r for r in rows[30:] if low<=float(r["height_cm"])<low+5 or
               (low==180 and float(r["height_cm"])==185)])
for r in rows:
    with zipfile.ZipFile(folder/f"run_{r['seed']}.zip") as z:
        stand = [x for x in csv.DictReader(io.TextIOWrapper(z.open("trace.csv"))) if x["posture"]=="stand"]
        assert len(stand)>0 and float(stand[-1]["drop_mm"])<=150
        if not int(r["passed"]):
            print("fail",r["seed"],r["height_cm"],r["drop_mm"],stand[-1]["err_mm"],r["failed"])
historical=[]
for path in Path("logs/eval_v09").glob("run_*.zip"):
    with zipfile.ZipFile(path) as z:
        last=[x for x in csv.DictReader(io.TextIOWrapper(z.open("trace.csv"))) if x["posture"]=="stand"][-1]
        historical.append((float(last["eye_z"]),path.stem,round(float(last["tilt_deg"]),3)))
print("12일차 서기 눈높이 상위 7개",sorted(historical,reverse=True)[:7])
