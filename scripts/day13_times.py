"""장면 기준 5 ms 간격, 일어서기 감지·계산 배분은 D07을 따른다."""
import numpy as np
from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import trapezoid_duration, joint_command
from check_stop_decel import rne
from eye_level_arm.run import CFG, EYES, REST
al = CFG["alignment"]
q = {k:np.radians(v) for k,v in CFG["pose_deg"].items()}
q["stand"]=q["scene_stand"]
for a,b in (("sit","stand"),("stand","sit"),("recline","stand"),("stand","recline"),("retreat","stand")):
    total=trapezoid_duration(q[a],q[b])
    e,g=EYES[b]
    y,z=(-1.02598,.1855) if b=="recline" else e[1:]
    first=None
    for t in np.arange(0,total+1.,.005):
        h,v,_=panel(joint_command(q[a],q[b],t))
        err=(v-z)*g[1]-(h-y)*g[2]+(CFG["standing"]["default_mm"]/1000 if b=="stand" else 0.)
        if al["min_m"]<=np.hypot(v-z,h-y)<=al["max_m"] and abs(err)<=al["error_mm"]/1000:
            first=t if first is None else first
        else:
            first=None
    print(a,b,round(total,4),first,round(first+(.6 if b=="stand" else .1),4))

for key, angles in {**CFG["pose_deg"], "rest": np.degrees(REST)}.items():
    y, z, _ = panel(np.radians(angles))
    print(key, "Y Z(table) mm", round(y*1000, 3), round(z*1000-5.5, 3),
          "gravity Nm", np.round(abs(rne(angles)[6:]), 5))
