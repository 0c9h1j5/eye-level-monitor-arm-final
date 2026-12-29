"""12·13일차. 실행이 끝난 뒤 추적표를 읽고 가동부 외접 상자까지의 거리를 잰다."""

import mujoco as mj
import numpy as np

from eye_level_arm.interfaces import Clearances
from eye_level_arm.safety.safety import gap_violation

from eye_level_arm.safety.scene_gap import BOXES, align_legs, nearest, scene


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
    align_legs(m, d)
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


def measure(rows, scale=1., *, end_s=120):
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
    if len(samples) != round(end_s*10) + 1:
        raise ValueError(f"{end_s}초 미완료")
    for key in groups:
        result[key+"_contacts"] = contacts[key]
        result[key+"_warnings"] = sum(r[key+"_warning"] for r in samples)
    return result, samples
