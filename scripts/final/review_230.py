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
refused = []
for i in power.valid_routes():
    q = power.waypoints(power.ROUTES["routes"][i])[0]
    old = bool(normal_goal(q, returning=True) and six_axis_ok(q))
    cur = bool(normal_goal(q) and six_axis_ok(q))
    p = plan_descent(q, REST, descent_segment_ok, model.ratio)
    counts[old, cur, p.result, p.reason] += 1
    if old and p.result!="ok":
        refused.append(int(i))
    if not old:
        assert p.result!="ok"
    info = [""]*3
    if p.result=="ok":
        assert p.q_goal[0] == q[0] and sum(p.durations_s) <= 30
        info = [round(sum(p.durations_s),6), int(bool(q[3] and (q[4] or q[5]) and not next(w for w in p.waypoints if not any(w[4:]))[3])),
                round(np.degrees(p.waypoints[-2][1]),3)]
    out.writerow([i,int(old),int(cur),int(six_axis_ok(q)),int(interlock_ok(q)),int(static_ok(q)),p.result,p.reason,*info])
print(counts,file=sys.stderr)
assert sum(counts.values()) == 230
# 113번은 출발에서 이미 R-10 위반. 이전 101개 중 나머지는 모두 계획이 나와야 한다.
assert refused == [113]
assert sum(n for (_,_,result,_),n in counts.items() if result=="ok")==100
