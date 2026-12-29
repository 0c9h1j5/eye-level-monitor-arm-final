"""현행 계획을 실제로 실행해 과거 230개 출발점을 모두 분류한다."""
import csv
import sys
from collections import Counter
import numpy as np
from check_descent_bank import power, REST, StopTorqueModel, plan_descent, descent_segment_ok
from eye_level_arm.safety.safety import normal_goal, six_axis_ok, interlock_ok, static_ok

model = StopTorqueModel()
out = csv.writer(sys.stdout,lineterminator="\n")
out.writerow(["index","old","current","six_axis","interlock","static","result","reason","time_s","combined","stage_j2"])
counts = Counter()
for i in power.valid_routes():
    q = power.waypoints(power.ROUTES["routes"][i])[0]
    old = bool(normal_goal(q, returning=True) and six_axis_ok(q))
    cur = bool(normal_goal(q) and six_axis_ok(q))
    p = plan_descent(q, REST, descent_segment_ok, model.ratio)
    counts[old, cur, p.result, p.reason] += 1
    info = [""]*3
    if p.result=="ok":
        assert p.q_goal[0] == q[0] and sum(p.durations_s) <= 30
        info = [round(sum(p.durations_s),6), int(bool(q[3] and (q[4] or q[5]) and not p.waypoints[0][3])),
                round(np.degrees(p.waypoints[-2][1]),3)]
    out.writerow([i,int(old),int(cur),int(six_axis_ok(q)),int(interlock_ok(q)),int(static_ok(q)),p.result,p.reason,*info])
print(counts,file=sys.stderr)
assert sum(counts.values()) == 230
assert all((result=="ok")==old for old,cur,result,reason in counts)
