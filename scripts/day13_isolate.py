"""43d1e94에서 J1·뒤 접기와 복귀 예외만 적용하고 기록 30개를 비교한다."""
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import zipfile


def main():
    root=Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory() as tmp:
        work=Path(tmp)
        subprocess.run(["git","archive","43d1e94","src","config","scripts","-o",str(work/"base.tar")],
                       cwd=root, check=True)
        with tarfile.open(work/"base.tar") as archive:
            archive.extractall(work,filter="data")
        for folder in ("models","scenes"):
            (work/folder).symlink_to(root/folder)
        path=work/"src/eye_level_arm/safety/safety.py"
        path.write_bytes((root/path.relative_to(work)).read_bytes())
        for name,old,new in [
            ("config/arm.toml","j1_limit_deg = 170","j1_limit_deg = 170\nj1_operating_limit_deg = 120"),
            ("src/eye_level_arm/decision/fsm.py","lambda a, b: interlock_segment_ok(a, b) and",
             "lambda a, b: interlock_segment_ok(a, b, returning=True) and"),
            ("src/eye_level_arm/run.py","plan_descent(ex.q_cmd, REST, segment_ok,",
             "plan_descent(ex.q_cmd, REST, lambda a,b: interlock_segment_ok(a,b,returning=True) and six_axis_segment_ok(a,b),")]:
            p=work/name
            assert old in p.read_text()
            p.write_text(p.read_text().replace(old,new))
        subprocess.run([sys.executable,"scripts/eval30.py","--out","out"],cwd=work,
                       env={**os.environ,"PYTHONPATH":str(work/"src")},check=True)
        for seed in range(100,130):
            name=f"run_{seed}.zip"
            with zipfile.ZipFile(root/"logs/eval_v09"/name) as a,zipfile.ZipFile(work/"out"/name) as b:
                for file in ("trace.csv","score.csv","events.jsonl","gaps.csv"):
                    assert a.read(file)==b.read(file),(seed,file)
        print("30/30 identical trace, score, events and gaps")


if __name__=="__main__":
    main()
