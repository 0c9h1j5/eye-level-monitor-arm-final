"""J2를 물리는 하강 105건과 평상 전환 20건의 표본 검사.

uv run --with python-fcl --with mujoco==4.1.0 python scripts/final/check_descent.py
선택 인자 0~5는 여섯 묶음 중 하나만 계산한다. 열은 이전 descent.csv와 같고 method는
move(평상 전환) 또는 descent(정지 출발 하강)다. 이전 old/O4 비교는 54ad3d1에서 재현한다.
"""

import itertools
import math
import sys
from functools import cache
from pathlib import Path

import fcl
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
import measure_scene as M
from eye_level_arm.run import CFG, REST, segment_ok, descent_segment_ok
from eye_level_arm.control.motion import (
    interlock_waypoints,
    return_points,
    route_command,
    trapezoid_duration,
    trapezoid_state,
)
from eye_level_arm.io.sim import StopTorqueModel

sc = M.Scene()
m, d = sc.m, sc.d
mod = StopTorqueModel()
G = sc.geoms
arm = [g for k in M.ARM[1:] for g in G[k]]
item = [g for k in M.ITEMS + ["책상"] for b in M.GROUPS[k] for g in G[b]]
per = [g for k in M.GROUPS["사람"] for g in G[k] if m.geom_contype[g]]
poses = {
    k: tuple(np.radians(CFG["pose_deg"][k])) for k in ["sit", "recline", "retreat"]
}
poses.update(stand=tuple(np.radians(CFG["pose_deg"]["scene_stand"])), rest=tuple(REST))
pairs = list(itertools.combinations(M.ARM, 2))
req = fcl.CollisionRequest()
# 물건과 사람은 고정한다. 두 부품 사이의 상대 배치는 사이에 있는 관절에만 의존한다.
groups = {g: i for i, k in enumerate(M.ARM) for g in G[k]}


@cache
def dist(x, y, angles, key):
    a, b = sc.obj(x), sc.obj(y)
    if fcl.collide(a, b, req, fcl.CollisionResult()):
        return 0.0
    return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())


def gap(B, key, q, limit):
    R = d.geom_xmat.reshape(-1, 3, 3)
    c = d.geom_xpos + np.einsum("ijk,ik->ij", R, m.geom_aabb[:, :3])
    w = np.einsum("ijk,ik->ij", abs(R), m.geom_aabb[:, 3:])
    u = np.maximum(abs(c[arm, None] - c[B]) - w[arm, None] - w[B], 0)
    low = np.linalg.norm(u, axis=2).ravel() * 1000
    best = (limit, None, None)
    for k in low.argsort():
        if low[k] >= best[0]:
            break
        x, y = arm[k // len(B)], B[k % len(B)]
        # 축 정렬 상자 외에 팔 부품 좌표계의 상자로도 하한을 잡는다
        rel = R[x].T
        lo = (
            np.linalg.norm(
                np.maximum(
                    abs(rel @ (c[x] - c[y]))
                    - m.geom_aabb[x, 3:]
                    - abs(rel @ R[y]) @ m.geom_aabb[y, 3:],
                    0,
                )
            )
            * 1000
        )
        if lo >= best[0]:
            continue
        r = dist(x, y, q[: groups[x]], key)
        if r < best[0]:
            best = (r, x, m.geom(y).name)
    return best


@cache
def coll(x, y, angles):
    return fcl.collide(sc.obj(x), sc.obj(y), req, fcl.CollisionResult())


def sample(q, mins, exact=False):
    def pose(key):
        if exact:
            sc.set_rad(key, v)
        else:
            sc.set(key, np.degrees(v))

    v = np.asarray(q)
    pose("sit")
    hit = any(
        coll(x, y, q[groups[x] : groups[y]])
        for a, b in pairs
        for x in G[a]
        for y in G[b]
    )
    r = gap(item, "item", q, mins[0])
    people = [gap(per, "sit", q, mins[1])[0]]
    for key in ("recline", "stand"):
        pose(key)
        people.append(gap(per, key, q, mins[1])[0])
    return (
        r[0],
        min(people),
        hit,
        r[2],
        max(
            abs(mod.torque(v, np.zeros(6), np.zeros(6)))
            * CFG["drive"]["torque_margin"]
            / CFG["drive"]["static_limit_nm"]
        ),
    )


def check(a, route=None, combined=None, stage_j2=None, *, capped=False, prefix=(), exact=False):
    descent = route is None
    seq = [a, *prefix, *(return_points(prefix[-1] if prefix else a, REST, descent_segment_ok, combined, stage_j2) if descent else route)]
    worst = 0.0
    mins = [40.00001,50.00001] if capped else [1e4, 1e4]
    hit = 0
    T = 0
    stat = 0
    thing = "-"
    valid = True
    for x, y in reversed(list(zip(seq, seq[1:]))):
        x, y = np.array(x), np.array(y)
        if np.array_equal(x, y):
            continue
        valid &= bool((descent_segment_ok if descent else segment_ok)(x, y))
        delta = y - x
        dur = trapezoid_duration(x, y, descent=descent)
        T += dur
        # 사다리꼴 속도의 최대는 평균의 2배 이하. 표본 사이의 관절 이동은 최대 0.5°다.
        steps = math.ceil(max(dur / 0.05, max(abs(np.degrees(delta))) / 0.25))
        for t in np.linspace(0, dur, steps + 1)[::-1]:
            progress, speed = trapezoid_state(x, y, t, descent=descent)
            q = x + delta * progress
            worst = max(worst, max(mod.ratio(q, delta * speed)))
            it, pe, h, k, s = sample(tuple(q if exact else np.round(q, 12)), mins, exact)
            if it < mins[0]:
                mins[0] = it
                thing = k
            mins[1] = min(mins[1], pe)
            hit |= int(h)
            stat = max(stat, s)
    if not T:
        it, pe, hit, thing, stat = sample(tuple(a), mins)
        mins = [it, pe]
    return [
        round(T + (CFG["power"]["pad_hold_s"] if T and descent else 0), 5),
        *np.round(mins, 5),
        int(hit),
        round(worst, 6),
        round(stat, 6),
        thing,
        int(valid),
    ]


if "--near-before" in sys.argv:
    from check_descent_bank import starts
    from eye_level_arm.control.motion import verified_returns, candidate_descent
    from eye_level_arm.safety.safety import normal_goal, six_axis_ok, front_margin_mm
    for name,q in starts():
        if tuple(q) not in verified_returns():
            continue
        v = np.array(q)
        v[4] += math.radians(-.001 if v[4]>0 else .001)
        p = candidate_descent(v,REST,descent_segment_ok,mod.ratio,combined=False)
        if p.reason=="하강 시간 초과" and front_margin_mm(v)<=0:
            p = candidate_descent(v,REST,descent_segment_ok,mod.ratio,combined=True)
        gap_mm = sample(tuple(p.waypoints[-2]),[100,100])[0] if p.result=="ok" else ""
        print(name,int(normal_goal(v) and six_axis_ok(v)),p.result,p.reason,gap_mm,sep=",",flush=True)
    sys.exit(0)

if "--eyes" in sys.argv:
    from eye_level_arm.control.ik import panel
    from eye_level_arm.control.motion import plan_move
    a = np.radians([0,19,-20,34,0,0])
    for y,z in ((-1.05,.85),(-1.1,.96),(-.65,.70),(-.73,1.)):
        p = plan_move(a,(0,y,z),(0,1,0),segment_ok,mod.ratio)
        h,k,t = panel(p.q_goal)
        print(y,z,"goal",np.degrees(p.q_goal),"drop",p.drop_mm,"distance",math.hypot(h-y,k-z),
              "err",1000*(k-z)+p.drop_mm,"tilt",np.degrees(t),flush=True)
        print("move",check(a,(*p.waypoints,p.q_goal)),flush=True)
        print("return",check(p.q_goal),flush=True)
    sys.exit(0)

if "--decimal" in sys.argv:
    from recheck_routes import decimals
    for name,q,combined,angle,_ in list(decimals())[int(sys.argv[-1])::4]:
        print(name,*check(q,combined=combined,stage_j2=angle,capped=True,exact=True),sep=",",flush=True)
    sys.exit(0)

if "--wrist-limits" in sys.argv:
    for sign in (-1,1):
        q = np.radians([0,10,0,0,sign*CFG["joint"]["j5_limit_deg"],0])
        print(f"limit_{sign}",*check(q,combined=False),sep=",",flush=True)
    sys.exit(0)

if "--outside" in sys.argv:
    for start in ([150,0,0,0,0,0],[0,-35,0,35,90,0]):
        print("fold" if start[4] else "yaw",*check(np.radians(start),combined=bool(start[4])),sep=",",flush=True)
    sys.exit(0)

if "--diagnose" in sys.argv:
    from check_descent_bank import starts
    for name,q in starts():
        if name not in ("113","185"):
            continue
        print(name+"_start",*sample(tuple(q), [1e4,1e4]),sep=",",flush=True)
        if name=="185":
            mid = (q[0],math.radians(10),*q[2:])
            print(name,*check(q,prefix=(mid,),combined=True),sep=",",flush=True)
    sys.exit(0)

if "--recheck" in sys.argv:
    from check_descent_bank import starts
    from eye_level_arm.control.motion import verified_returns
    jobs = []
    for name, q in starts():
        angle = verified_returns().get(tuple(q))
        if angle is not None:
            v = np.array(q)
            v[4] += math.radians(-.001 if v[4]>0 else .001)
            jobs.append(("near_"+name, v, True, angle))
        else:
            jobs.append((name, q, False, None))
    for name,q,combined,angle in jobs[int(sys.argv[-1])::4]:
        print(",".join(map(str,[name,*check(q,combined=combined,stage_j2=angle,capped=name not in ("113","185"))])),flush=True)
    sys.exit(0)

if "--offset" in sys.argv:
    from review_routes import offset_starts, OFFSET_J2_DEG
    for name, q in list(offset_starts())[int(sys.argv[2])::4]:
        print(",".join(map(str, [name, "offset", *check(q, combined=True, stage_j2=math.radians(OFFSET_J2_DEG))])), flush=True)
    sys.exit(0)

if "--review" in sys.argv:
    from review_routes import review_starts
    for name, q in list(review_starts())[int(sys.argv[2])::4]:
        print(",".join(map(str, [name, "combined", *check(q, combined=True)])), flush=True)
    sys.exit(0)

if "--portrait" in sys.argv:
    from check_descent_bank import portrait_starts
    for name, q in portrait_starts():
        print(",".join(map(str, [name, "descent", *check(q)])), flush=True)
    sys.exit(0)

jobs = list(poses.items())
for index, (a, b) in enumerate(itertools.permutations(poses, 2)):
    x = poses[a]
    pts = interlock_waypoints(x, poses[b], segment_ok)
    if len(sys.argv) == 1 or index % 6 == int(sys.argv[1]):
        print(",".join(map(str, [f"{a}-{b}", "move", *check(x, pts)])), flush=True)
    times = [trapezoid_duration(u, v) for u, v in zip([x, *pts], pts)]
    for j in range(1, 6):
        jobs.append(
            (f"{a}-{b}-{j}", tuple(route_command(x, pts, times, sum(times) * j / 6)))
        )
by_q = {}
for name, q in jobs:
    by_q.setdefault(tuple(np.round(q, 12)), []).append((name, q))
# 6등분 실행 가능. 양방향의 동일 출발점은 한 번 계산한다.
batches = list(by_q.values())
if len(sys.argv) > 1:
    batches = batches[int(sys.argv[1]) :: 6]
for cases in batches:
    name, q = cases[0]
    row = check(q)
    for n, _ in cases:
        print(",".join(map(str, [n, "descent", *row])), flush=True)
