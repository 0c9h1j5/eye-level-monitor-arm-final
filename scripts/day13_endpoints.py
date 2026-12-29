"""키 양끝의 세 목표에서 사람 세 자세를 고정해 복귀 표본의 간격을 검사한다."""
import math

import mujoco as mj
import numpy as np

from eval_gap import scene, place, nearest
from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import plan_descent, plan_move, route_command
from eye_level_arm.run import REST, StopTorqueModel, Scenario, descent_segment_ok, segment_ok

model = StopTorqueModel()
for height in (150, 185):
    sc = Scenario(height_cm=height)
    m,d,moving,groups = scene(sc.scale)
    people = {}
    q = REST
    for t,p in [(0,"sit"),(12,"recline"),(25,"stand")]:
        sc.update(t)
        people[p] = (*sc.eye(t+2), sc.shoulder(t+2))
    for pose,(eye,gaze,_) in people.items():
        fit = plan_move(q,eye,gaze,segment_ok,model.ratio)
        q = fit.q_goal
        ret = plan_descent(q,REST,descent_segment_ok,model.ratio)
        assert ret.result=="ok"
        y,z,_=panel(q)
        for key,(e,g,shoulder) in people.items():
            row = dict(eye_y=e[1],eye_z=e[2],shoulder_y=shoulder[0],shoulder_z=shoulder[1],
                       fraction=1,posture=key,dist_m=np.hypot(y-e[1],z-e[2]),
                       **{f"q{i}_deg":v for i,v in enumerate(np.degrees(q),1)})
            place(m,d,row,key)
            best=[math.inf,math.inf]
            duration=sum(ret.durations_s)
            for t in np.linspace(0,duration,math.ceil(duration/.05)+1):
                d.qpos[:6]=route_command(q, (*ret.waypoints,ret.q_goal),ret.durations_s,t,descent=True)
                mj.mj_forward(m,d)
                for i,k in enumerate(("person","item")):
                    if i and key!="sit":
                        continue
                    best[i]=min(best[i],nearest(m,d,moving,groups[k])[0]*1000)
            print(height,pose,key,round(duration,5),round(best[0],3),round(best[1],3) if key=="sit" else "-",flush=True)
