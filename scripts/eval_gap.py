"""12일차 전용. 실행이 끝난 뒤 추적표를 읽고 가동부 외접 상자까지의 거리를 잰다."""
from pathlib import Path

import mujoco as mj
import numpy as np

from eye_level_arm.interfaces import Clearances
from eye_level_arm.safety.safety import gap_violation

ROOT = Path(__file__).resolve().parents[1]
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


def place(m, d, row, previous):
    """demo_replay와 같은 자세 보간. 눈과 어깨는 기록값에 맞춘다."""
    a, b = m.key(previous), m.key(row["posture"])
    u = float(row["fraction"])
    d.mocap_pos[:] = ((1-u)*a.mpos + u*b.mpos).reshape(-1, 3)
    q = ((1-u)*a.mquat + u*b.mquat).reshape(-1, 4)
    d.mocap_quat[:] = q / np.linalg.norm(q, axis=1)[:, None]
    d.qpos[:6] = np.radians([float(row[f"q{j}_deg"]) for j in range(1, 7)])
    mj.mj_forward(m, d)
    base = d.body("arm_base").xpos
    for body, site, key in (("person_user_head", "user_eye", "eye"),
                            ("person_user", "user_shoulder_l", "shoulder")):
        target = base[1:] + [float(row[key+"_y"]), float(row[key+"_z"])]
        d.mocap_pos[m.body(body).mocapid[0], 1:] += target - d.site(site).xpos[1:]
    mj.mj_forward(m, d)
    if abs(np.linalg.norm(d.site("user_eye").xpos - d.site("panel_front").xpos)
           - float(row["dist_m"])) > .00006:
        raise ValueError(f"눈–화면 재생 불일치 {row['t']}")


def rim_gap(head, radius):
    """화면 좌표계(m). 머리 구와 외접 상자의 상하좌우 네 옆면까지 거리."""
    lo, hi = np.array(BOXES["monitor"]) / 1000
    delta = head - np.clip(head, lo, hi)
    distances = []
    for axis in (0, 2):
        for side in (lo, hi):
            v = delta.copy()
            v[axis] = head[axis] - side[axis]
            distances.append(np.linalg.norm(v))
    return min(distances) - radius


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


def measure(rows, scale=1.):
    m, d, moving, groups = scene(scale)
    previous = current = "sit"
    before = {}
    contacts = dict.fromkeys(groups, 0)
    result = {}
    samples = []
    for i, row in enumerate(rows):
        t = float(row["t"])
        if t != i / 10:
            raise ValueError("0.1초 표본 누락")
        if current != row["posture"]:
            previous, current = current, row["posture"]
        place(m, d, row, previous)
        panel = d.geom("box_monitor")
        head = panel.xmat.reshape(3, 3).T @ (d.geom("user_head").xpos-panel.xpos)
        head += np.mean(BOXES["monitor"], axis=0)/1000
        sample = dict(t=t, head_rim_mm=1000*rim_gap(head, m.geom("user_head").size[0]))
        for key, targets in groups.items():
            gap, part, target = nearest(m, d, moving, targets)
            if not np.isfinite(gap) or gap >= 5:
                raise ValueError("거리 계산 실패")
            if gap <= 0 < before.get(key, 5.):
                contacts[key] += 1
            def pair(x):
                return Clearances(x, 5.) if key == "item" else Clearances(5., x)
            # D03 표본 거리와 감지 지연을 고려한 예측 경고를 구분한다.
            now = pair(gap)
            sample[key+"_warning"] = int(gap_violation(now, pair(before.get(key, gap)), .1))
            before[key] = gap
            if gap*1000 < result.get(key+"_mm", np.inf):
                result[key+"_mm"] = gap*1000
                result[key+"_s"] = t
                result[key+"_pair"] = part+"/"+target
                result[key+"_violation"] = int(gap_violation(now, now, .1))
            sample[key+"_mm"] = gap*1000
            sample[key+"_pair"] = part+"/"+target
        samples.append(sample)
    if len(samples) != 1201:
        raise ValueError("120초 미완료")
    for key in groups:
        result[key+"_contacts"] = contacts[key]
        result[key+"_warnings"] = sum(r[key+"_warning"] for r in samples)
    return result, samples
