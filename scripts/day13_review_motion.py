"""독립 검수 K09와 거리 경계 사례. 사람 크기를 바꾼 장면에서 실제 추적을 다시 잰다."""
import csv
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
from eval_gap import scene, place, nearest
from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import plan_move, plan_descent
from eye_level_arm.run import run, Scenario, StopTorqueModel, segment_ok, descent_segment_ok, REST

model = StopTorqueModel()
p = plan_move(np.radians([0,19,-20,34,0,0]), (0,-.730,1.), (0,1,0),segment_ok,model.ratio)
y,z,angle = panel(p.q_goal)
print("standing", p.result, np.degrees(p.q_goal), "drop mm", p.drop_mm,
      "distance m", np.hypot(y+.730,z-1), "error mm", (z-1)*1000+p.drop_mm,
      "tilt deg", np.degrees(angle), "time s", sum(p.durations_s), flush=True)
for height in (150,185):
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        run(out,[(.5,"register"),(1.,"palm"),(12.,"to_recline"),(23.,"palm"),(26.,"end")],
            height_cm=height,logs=out)
        with (out/"trace.csv").open() as f:
            rows = list(csv.DictReader(f))[230:]
        m,d,moving,groups = scene(Scenario(height_cm=height).scale)
        gap = np.full(2,np.inf)
        for r in rows:
            place(m,d,r,"recline")
            gap = np.minimum(gap,[nearest(m,d,moving,groups[key])[0]*1000 for key in ("person","item")])
        def q(row):
            return np.radians([float(row[f"q{i}_deg"]) for i in range(1,7)])
        delta = np.subtract(panel(q(rows[-1])),panel(q(rows[0])))
        plan = plan_descent(q(rows[-1]),REST,descent_segment_ok,model.ratio)
        print(height, "S10 ticks", sum(r["state"]=="S10" for r in rows),
              "Y Z mm", delta[:2]*1000, "stopped s", next(r["t"] for r in rows[20:] if r["stopped"]=="1"),
              "person item mm", gap, "descent", plan.result, sum(plan.durations_s), flush=True)
