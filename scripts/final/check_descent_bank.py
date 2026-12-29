"""새 하강 105건, GH1 구동 모델의 보수 손실과 4S6P 단자전압. 실측이나 230경로 재검증은 아니다.

uv run python scripts/final/check_descent_bank.py
"""
import itertools
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]
import check_return_paths as power
from check_reserve_bank import bank
from eye_level_arm.control.motion import (candidate_descent, _progress_limits, interlock_waypoints, plan_descent,
                                          route_command, trapezoid_duration, trapezoid_state)
from eye_level_arm.io.sim import StopTorqueModel
from eye_level_arm.run import CFG, REST, segment_ok, descent_segment_ok

DT, P = power.DT, power.POWER


def portrait_starts():
    for pose in ("scene_stand", "recline"):
        for angle in (-92, 92):
            yield f"{pose}_{angle}", tuple(np.radians([*CFG["pose_deg"][pose][:5], angle]))


def starts():
    if "--decimal" in sys.argv:
        from recheck_routes import decimals
        for name,q,*_ in decimals():
            yield name,q
        return
    if "--wrist-limits" in sys.argv:
        for sign in (-1,1):
            yield f"limit_{sign}",tuple(np.radians([0,10,0,0,sign*CFG["joint"]["j5_limit_deg"],0]))
        return
    if "--supplement" in sys.argv:
        from recheck_routes import variants
        for name,q,*_ in variants():
            yield name,q
        return
    if "--current" in sys.argv:
        from eye_level_arm.safety.safety import normal_goal, six_axis_ok
        yield from portrait_starts()
        for i in power.valid_routes():
            q = power.waypoints(power.ROUTES["routes"][i])[0]
            if normal_goal(q, returning=True) and six_axis_ok(q):
                yield str(i),q
        return
    if "--offset" in sys.argv:
        from review_routes import offset_starts
        yield from offset_starts()
        return
    if "--review" in sys.argv:
        from review_routes import review_starts
        yield from review_starts()
        return
    if "--portrait" in sys.argv:
        yield from portrait_starts()
        return
    poses = {k: tuple(np.radians(CFG["pose_deg"][k])) for k in ("sit", "recline", "retreat")}
    poses.update(stand=tuple(np.radians(CFG["pose_deg"]["scene_stand"])), rest=tuple(REST))
    yield from poses.items()
    for a, b in itertools.permutations(poses, 2):
        x = poses[a]
        pts = interlock_waypoints(x, poses[b], segment_ok)
        times = [trapezoid_duration(u, v) for u, v in zip([x, *pts], pts)]
        for j in range(1, 6):
            yield f"{a}-{b}-{j}", tuple(route_command(x, pts, times, sum(times)*j/6))


def traces():
    model = mujoco.MjModel.from_xml_path(str(power.MODEL))
    data = mujoco.MjData(model)
    stop = StopTorqueModel()
    r = power.ROUTES
    ratio, km, inertia = (np.asarray(r[k]) for k in ("ratio", "Km_Nm_per_sqrt_W", "IREF_kgm2"))
    eta = r["efficiency"]

    def watts(q, v=np.zeros(6), acc=np.zeros(6)):
        # check_return_paths.motor_power의 hold 조건. 회생은 차감하지 않는다.
        data.qpos[:], data.qvel[:], data.qacc[:] = q, v, acc
        mujoco.mj_inverse(model, data)
        tau = data.qfrc_inverse + inertia * acc
        tm = np.where((tau*v > 0) | (v == 0), tau / (ratio*eta), tau*eta / ratio)
        return ((tm/km)**2).sum() + np.maximum(tau*v, 0).sum()/eta

    if "--hold113" in sys.argv:
        q = power.waypoints(power.ROUTES["routes"][113])[0]
        hold = watts(q)
        for seconds in (P["block_wait_s"], P["descent_s"], P["descent_s"] + P["block_wait_s"]):
            w = np.full((1,round(seconds/DT)), hold)
            for fault in (False,True):
                ok,v = bank(w,np.ones_like(w,bool),P["reserve_series"],P["reserve_parallel"],fault,dt_s=DT)
                print(seconds, "s 모터 W", hold, "기타 W", P["nonmotor_w"], "단선", fault, "통과", ok[0], "최저 V", v)
        return

    candidate = True if {"--review", "--offset"}.intersection(sys.argv) else None
    stage = None
    if "--offset" in sys.argv:
        from review_routes import OFFSET_J2_DEG
        stage = math.radians(OFFSET_J2_DEG)
    for name, q in starts():
        if name == "rest":
            yield name, [], 0.0
            continue
        if "--decimal" in sys.argv:
            from recheck_routes import decimals
            stage = next(row[3] for row in decimals() if row[0] == name)
            plan = candidate_descent(q,REST,descent_segment_ok,stop.ratio,combined=True,stage_j2=stage)
        elif "--wrist-limits" in sys.argv:
            plan = candidate_descent(q,REST,descent_segment_ok,stop.ratio,combined=False)
        elif candidate:
            plan = candidate_descent(q, REST, descent_segment_ok, stop.ratio, combined=True, stage_j2=stage)
        else:
            plan = plan_descent(q, REST, descent_segment_ok, stop.ratio)
        if plan.result != "ok":
            if "--portrait" in sys.argv or ("--current" in sys.argv and name=="113"):
                print(name, plan.reason, "전원 미판정")
                continue
            raise ValueError((name, plan.reason))
        out = []
        for x, y, dur in zip((q, *plan.waypoints), plan.waypoints, plan.durations_s):
            delta = np.subtract(y, x)
            speed, acc = _progress_limits(x, y, descent=True)
            ta = min(speed/acc, dur/2)
            # 구간마다 10 ms 단위로 올림하고 각 구간 안에서 중점을 표본으로 삼는다.
            n = math.ceil(dur/DT)
            for t in (np.arange(n)+0.5)*dur/n:
                s, v = trapezoid_state(x, y, t, descent=True)
                a = acc if t < ta else (-acc if t > dur-ta else 0.)
                out.append(watts(x + delta*s, delta*v, delta*a))
        out.extend([watts(plan.q_goal)] * math.ceil(plan.durations_s[-1]/DT))
        yield name, out, watts(q)


def main():
    rows = list(traces())
    if not rows:
        return
    if not {"--decimal", "--portrait", "--review", "--offset", "--current", "--supplement", "--wrist-limits"}.intersection(sys.argv):
        print(len(rows), "건 중 이미 안착한 쉬기 1건은 하강과 버티기 모두 0 J로 제외")
    for wait in (0., P["block_wait_s"]):
        active = [(name, [hold]*round(wait/DT) + path) for name, path, hold in rows if path]
        w = np.zeros((len(active), max(len(path) for _, path in active)))
        mask = np.zeros_like(w, bool)
        for i, (_, path) in enumerate(active):
            w[i, :len(path)] = path
            mask[i, :len(path)] = True
        energy = (w.sum(axis=1) + mask.sum(axis=1)*P["nonmotor_w"])*DT
        print(wait, "s, 부하 최대 J", energy.max(), active[energy.argmax()][0])
        for fault in (False, True):
            ok, v = bank(w, mask, P["reserve_series"], P["reserve_parallel"], fault, dt_s=DT)
            print("단선", fault, "통과", ok.sum(), "/", len(active), "최저 V", v,
                  "실패", [active[i][0] for i in np.flatnonzero(~ok)])


if __name__ == "__main__":
    main()
