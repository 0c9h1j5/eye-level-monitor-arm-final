"""150 ms 감속 시작 상태의 받침 하중 탐색. 양 끝까지의 가감속 거리로 속도를 제한한다."""
from concurrent.futures import ProcessPoolExecutor

from search_stop_limits import LO, HI, DECEL, cs, np, differential_evolution
from eye_level_arm.safety.safety import front_margin_mm, INTERLOCK, JOINT


def search(args):
    limit, front, side, seed = args
    low, high = LO.copy(), HI.copy()
    low[0], high[0], low[2] = -limit, limit, JOINT["j3_operating_min_deg"]
    # J3 양수에서는 손목을 고정하고 연동을 적용
    from eye_level_arm.safety.safety import j4_interlock_max_deg

    def value(x, report=False):
        q = x[:6].copy()
        if q[2] > INTERLOCK["j3_wrist_free_max_deg"]:
            q[4:] = 0
            if q[2] > INTERLOCK["j3_above_deg"] and q[3] > j4_interlock_max_deg(q[1]):
                return 1e5
        if front and front_margin_mm(np.radians(q)) <= 0:
            return 1e5
        v = x[6:] * np.minimum(cs.SPEED, np.sqrt(2*cs.ACC*np.radians(np.minimum(q-low,high-q))))
        if q[2] > INTERLOCK["j3_wrist_free_max_deg"]:
            v[4:] = 0
        r = cs.rne(q, v, -v/DECEL)
        moment = cs.side_tip(r) if side else cs.tip_moment(r)
        force = moment / (cs.SIDE_LEVER if side else cs.PAD_LEVER)
        if report:
            return [*args, force, moment, *cs.clamp(force*cs.PAD_LEVER)[1:], *q, *np.degrees(v)]
        return -force

    res = differential_evolution(value, list(zip(low,high))+[(-1,1)]*6,
                                 seed=seed, tol=1e-7, maxiter=350)
    return value(res.x, True)


if __name__ == "__main__":
    import csv
    import sys
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow("limit front side seed N Nm tighten_Nm plate bolt q1 q2 q3 q4 q5 q6 v1 v2 v3 v4 v5 v6".split())
    with ProcessPoolExecutor(4) as pool:
        writer.writerows(pool.map(search, [(a,b,s,k) for a,b in [(JOINT["j1_limit_deg"],0),(JOINT["j1_limit_deg"],1),(135,1),(JOINT["j1_operating_limit_deg"],1)]
                                          for s in (0,1) for k in (7,11,23)]))
