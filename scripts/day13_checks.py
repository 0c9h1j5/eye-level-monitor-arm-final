"""uv run python scripts/day13_checks.py, repo root. No writes."""
import itertools
import math
from collections import Counter

import mujoco as mj
import numpy as np

import check_return_paths as legacy
from check_stop_decel import EDGE_Y, corners
from eye_level_arm.control.motion import (interlock_waypoints, plan_descent, plan_move,
                                          stop_ratio_along)
from eye_level_arm.run import (CFG, REST, Scenario, StopTorqueModel, descent_segment_ok,
                               segment_ok)
from eye_level_arm.safety.safety import front_margin_mm, normal_goal, six_axis_ok

model = StopTorqueModel()
m = mj.MjModel.from_xml_path("scenes/desk_final.xml")
d = mj.MjData(m)
poses = {k: np.radians(CFG["pose_deg"][k]) for k in ("sit", "recline", "retreat", "scene_stand")}
poses["rest"] = REST
edge = EDGE_Y*1000


def rear(q):
    d.qpos[:6] = q
    mj.mj_forward(m, d)
    out = {}
    for i in range(m.ngeom):
        body = m.body(m.geom_bodyid[i]).name
        if body not in ("column", "monitor", "wrist", "gimbal", "link1", "link2"):
            continue
        j = m.geom_dataid[i]
        v = m.mesh_vert[m.mesh_vertadr[j]:][:m.mesh_vertnum[j]]
        y = (v @ d.geom(i).xmat.reshape(3,3)[1]).max()+d.geom(i).xpos[1]-d.body("arm_base").xpos[1]
        out[body] = max(out.get(body,-1e3),1000*y-edge)
    return max(out.values()), out["monitor"]


for k,q in poses.items():
    for j in [0,120]:
        p = q.copy()
        p[0] = np.radians(j)
        print(k, j, "mesh_all, monitor, corners", *np.round([*rear(p),corners(np.degrees(p))[:,1].max()-edge],3))
maximum = -1e3
for a,b in itertools.permutations(poses.values(),2):
    for p in interlock_waypoints(a,b,segment_ok):
        for q in np.linspace(a,p,101):
            maximum = max(maximum, -front_margin_mm(q)-edge)
        a = p
print("max rear nominal screen corners", maximum)
totals = Counter()
for i in legacy.valid_routes():
    route = legacy.ROUTES["routes"][i]
    q = legacy.waypoints(route)[0]
    inside = normal_goal(q) and six_axis_ok(q)
    old = normal_goal(q, returning=True) and six_axis_ok(q)
    totals[old,inside, abs(q[0])>math.radians(120), front_margin_mm(q)<=0] += 1
print("legacy 230 (old_ok, new_ok, yaw_out, folded)", totals)
print("longest legacy",max(legacy.timing(legacy.ROUTES["routes"][i])[0] for i in legacy.valid_routes()))
for height in (150,185):
    sc = Scenario(height_cm=height)
    q = REST
    for t,pose in [(0,"sit"),(12,"recline"),(25,"stand")]:
        sc.update(t)
        e,g = sc.eye(t+2)
        shoulder = sc.shoulder(t+2)
        plan = plan_move(q,e,g,segment_ok,model.ratio)
        print(height,pose,plan.result,plan.drop_mm,plan.reason)
        if plan.result!="ok":
            continue
        ratio = max(max(model.ratio(x,np.zeros(6))) for x in [q,plan.q_goal])
        for b in (*plan.waypoints,plan.q_goal):
            ratio = max(ratio, stop_ratio_along(q,b,model.ratio))
            q = b
        back = plan_descent(q,REST,descent_segment_ok,model.ratio)
        print("angles",np.round(np.degrees(q),4),"move",sum(plan.durations_s),"stop",ratio,
              "return",back.result,sum(back.durations_s or ()),back.reason)
        d.qpos[:6] = q
        mj.mj_forward(m,d)
        cam=d.cam("screen_cam")
        for label,p in [("eye",e),("hand",[-.2*sc.scale,shoulder[0]+.2,shoulder[1]])]:
            x,y,z = cam.xmat.reshape(3,3).T@(p+d.body("arm_base").xpos-cam.xpos)
            print(label,"horizontal vertical",np.round(np.degrees(np.arctan2([x,y],-z)),2),
                  bool(max(abs(y),.75*abs(x)) < -z*math.tan(math.radians(35))))
