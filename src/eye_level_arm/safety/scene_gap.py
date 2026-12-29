"""최종 책상 장면의 가동부 외접 상자와 고정 물건·사람 표본 검사."""
from functools import lru_cache
from pathlib import Path
import math
import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
# monitor_arm.step 영점 솔리드별 BRepBndLib.AddOptimal(삼각화·공차 끔).
# 관절 원점을 뺀 mm, 캡·패드·센서 포함, 소수점 아래는 바깥으로 올림.
BOXES = {
    "column": ((-44, -52, 0), (44, 44, 156)),
    "link1": ((-43, -42, -42), (43, 42, 406)),
    "link2": ((-43, -266, -42), (43, 42, 42)),
    "wrist": ((-33, -76, -37), (33, 32, 32)),
    "gimbal": ((-41, -57, -60), (41, 24, 22)),
    "monitor": ((-306, -55, -182), (306, 4, 203)),
}


def nearest(m, d, moving, targets):
    return min((mj.mj_geomDistance(m, d, i, j, 5., None),
                m.geom(i).name, m.geom(j).name) for i in moving for j in targets)


def scene(scale=1.):
    spec = mj.MjSpec.from_file(str(ROOT / "scenes/desk_final.xml"))
    for name, bounds in BOXES.items():
        lo, hi = np.array(bounds) / 1000
        spec.body(name).add_geom(name="box_"+name, type=mj.mjtGeom.mjGEOM_BOX,
                                 pos=(lo+hi)/2, size=(hi-lo)/2, mass=0.,
                                 contype=0, conaffinity=0)
    if scale != 1.:
        for g in spec.geoms:
            if g.name.startswith("user_"):
                g.size[:] *= scale
                if np.any(g.fromto):
                    g.fromto[:] *= scale
                else:
                    g.pos[:] *= scale
        for site in spec.sites:
            if site.name.startswith("user_"):
                site.pos[:] *= scale
    m = spec.compile()
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("sit").id)
    moving = [m.geom("box_"+name).id for name in BOXES]
    groups = {"item": [], "person": []}
    for i in range(m.ngeom):
        name = m.geom(i).name
        if name.startswith(("desk_", "item_")):
            groups["item"].append(i)
        if name.startswith("user_"):
            groups["person"].append(i)
    assert len(groups["item"]) == 9 and len(groups["person"]) >= 19
    return m, d, moving, groups



def align_legs(m, d):
    """기록에서 맞춘 골반을 기준으로 넓적다리의 +Y 끝에 정강이를 잇는다."""
    thigh = m.body("person_user_thigh").mocapid[0]
    shin = m.body("person_user_shin").mocapid[0]
    hip = d.mocap_pos[m.body("person_user").mocapid[0]]
    d.mocap_pos[thigh] = hip
    leg = m.geom("user_thigh_l")
    knee = np.array([0., leg.pos[1]+leg.size[1], 0.])
    offset = np.empty(3)
    mj.mju_rotVecQuat(offset, knee, d.mocap_quat[thigh])
    d.mocap_pos[shin] = hip + offset


@lru_cache(maxsize=128)
def yaw_path_clear(points, durations, item_gap, person_gap):
    """표 밖 J1 회전, 손목 0° 경로를 고정 장면에서 보수적으로 거른다."""
    from eye_level_arm.control.motion import trapezoid_state
    m,d,moving,groups = scene()
    for key in ("sit", "recline", "stand"):
        mj.mj_resetDataKeyframe(m,d,m.key(key).id)
        for x,y,t in zip(points,points[1:],durations):
            delta = np.subtract(y,x)
            count = math.ceil(max(t/.05,max(abs(np.degrees(delta)))/.25))
            for u in np.linspace(0,t,count+1):
                f,_ = trapezoid_state(x,y,u,descent=True)
                d.qpos[:6] = x+delta*f
                mj.mj_forward(m,d)
                if key=="sit" and not nearest(m,d,moving,groups["item"])[0] >= item_gap:
                    return False
                if not nearest(m,d,moving,groups["person"])[0] >= person_gap:
                    return False
    return True
