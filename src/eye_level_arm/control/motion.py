"""길을 계획하고 매 걸음 관절 명령을 만든다(D06-5·D06-6). 사다리꼴 시간 함수, 연동 경유점, 정지 토크 검사, 계획(plan_move)과 명령(route_command)이 같은 시간 함수를 쓴다."""
from __future__ import annotations

import math
from functools import lru_cache
from typing import TYPE_CHECKING

import numpy as np

from eye_level_arm.config import DEFAULT_CONFIG, load_config
from eye_level_arm.io.sim import static_segment_ok

if TYPE_CHECKING:
    from eye_level_arm.interfaces import MovePlan


CONFIG = load_config()
POWER = CONFIG["power"]
SETBACK = math.radians(POWER["setback_j2_deg"])
STAGE = math.radians(POWER["o4_stage_deg"])
T_MOVE = CONFIG["motion"]["move_s"]
DT = CONFIG["cycle"]["step_ms"] / 1000
J4_FLOOR_RAD = math.radians(min(CONFIG["interlock"]["j4_max_deg"]))
SPEED_RAD = np.radians(CONFIG["joint"]["cmd_speed_deg_s"])
ACCEL_RAD = np.radians(CONFIG["joint"]["cmd_accel_deg_s2"])
STOP_DECEL_S = CONFIG["safety"]["stop_decel_s"]
MIN_SEGMENT_S = CONFIG["motion"]["min_segment_s"]


def time_profile(duration_s=T_MOVE) -> tuple:
    """D06-5 이동 시간 배분에 따른 minimum jerk 진행률. 회귀 장면은 시간을 따로 준다."""
    t = np.linspace(0, duration_s, round(duration_s / DT) + 1)
    u = t / duration_s
    return t, 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def _progress_limits(q_from, q_goal, scale=1.0, descent=False):
    d = np.abs(np.asarray(q_goal, float) - np.asarray(q_from, float))
    moving = d > 0
    if not moving.any():
        return None
    speed, accel = SPEED_RAD, ACCEL_RAD
    if descent:
        approach = (not moving[[0,3,4,5]].any() and moving[2]
                    and q_from[2] == math.radians(POWER["o4_stage_deg"])
                    and q_goal[2] == math.radians(CONFIG["rest"]["j3_deg"]))
        mode = "approach" if approach else "return"
        speed = np.minimum(speed, math.radians(POWER[mode + "_deg_s"]))
        accel = np.minimum(accel, math.radians(POWER[mode + "_accel_deg_s2"]))
    return min(speed[moving] * scale / d[moving]), min(accel[moving] * scale**2 / d[moving])


def trapezoid_duration(q_from, q_goal, scale=1.0, descent=False) -> float:
    """출발·목표 관절각(rad) → 모든 관절이 같은 진행률로 움직이는 사다리꼴 속도의 최소 시간(s).

    진행률의 속도·가속 한도는 관절마다 (명령 한도 ÷ 이동각)의 최솟값이다. 최고 속도에 닿기 전에 반을
    지나면 삼각형이 된다. 근거: D06-5, R-03.
    """
    return _duration(_progress_limits(q_from, q_goal, scale, descent))


def _duration(lim):
    if lim is None:
        return 0.0
    v, a = lim
    if v * v / a >= 1:
        return 2 * math.sqrt(1 / a)
    return 1 / v + v / a


def trapezoid_progress(q_from, q_goal, t, scale=1.0) -> float:
    """출발·목표 관절각(rad), 경과 시간(s) → 진행률 0~1 (trapezoid_duration과 같은 사다리꼴)."""
    return trapezoid_state(q_from, q_goal, t, scale)[0]


def trapezoid_state(q_from, q_goal, t, scale=1.0, descent=False) -> tuple:
    """진행률과 진행률 속도(1/s). 계획과 명령, 정지 토크 검사가 같은 시간 함수를 쓴다."""
    lim = _progress_limits(q_from, q_goal, scale, descent)
    return _state(lim, _duration(lim), t)


def _state(lim, total, t):
    if lim is None:
        return 1.0, 0.0
    v, a = lim
    t = min(max(float(t), 0.0), total)
    ta = min(v / a, total / 2)
    vp = a * ta
    if t < ta:
        return 0.5 * a * t * t, a * t
    if t <= total - ta:
        return 0.5 * a * ta * ta + vp * (t - ta), vp
    return 1 - 0.5 * a * (total - t) ** 2, a * (total - t)


def stop_ratio_along(q_from, q_goal, ratio_fn, scale=1.0, points=None, descent=False) -> float:
    """사다리꼴 경로를 points개 점으로 나눠, 각 점에서 정지할 때 J2~J4 필요 토크 × 여유 ÷ 전류 한도의 최댓값.

    ratio_fn(q_rad, v_rad_s)는 세 관절의 비율을 돌려준다(연결 층의 동역학 모델을 인자로 받는다).
    """
    points = points or CONFIG["drive"]["path_check_points"]
    lim = _progress_limits(q_from, q_goal, scale, descent)
    total = _duration(lim)
    a = np.asarray(q_from, float)
    delta = np.asarray(q_goal, float) - a
    states = np.array([_state(lim, total, t) for t in np.linspace(0, total, points)])
    positions = a + delta * states[:, :1]
    velocities = delta * states[:, 1:]
    worst = 0.0
    for q, v in zip(positions, velocities):
        ratio = float(np.max(ratio_fn(q, v)))
        if not math.isfinite(ratio):
            return math.inf
        worst = max(worst, ratio)
    return worst


def stop_checked_duration(q_from, q_goal, ratio_fn, limit=None, min_scale=0.05):
    """정지 토크 검사(D06-4, 명세 control_motion 8). 최소 시간 경로가 한도(0.95)를 넘으면 시간을 늘려(속도 비율을 줄여)
    한도 안에 드는 가장 짧은 시간을 찾는다. (시간 s, 속도 비율, 최대 비율). 비율을 min_scale까지 줄여도 안 되면 None.
    """
    limit = CONFIG["drive"]["stop_ratio_max"] if limit is None else limit
    r = stop_ratio_along(q_from, q_goal, ratio_fn)
    if r <= limit:
        return trapezoid_duration(q_from, q_goal), 1.0, r
    if stop_ratio_along(q_from, q_goal, ratio_fn, min_scale) > limit:
        return None
    lo, hi = min_scale, 1.0
    for _ in range(12):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if stop_ratio_along(q_from, q_goal, ratio_fn, mid) <= limit else (lo, mid)
    return trapezoid_duration(q_from, q_goal, lo), lo, stop_ratio_along(q_from, q_goal, ratio_fn, lo)


def route_duration(q_from, route) -> float:
    """출발 관절각과 차례로 지날 자세들(rad) → 구간마다 멈추며 사다리꼴로 이은 전체 시간(s)."""
    seq = [q_from, *route]
    return sum(trapezoid_duration(a, b) for a, b in zip(seq, seq[1:]))


def stop_velocity(v_start, t, decel_s=STOP_DECEL_S) -> np.ndarray:
    """정지 시작 관절 속도(rad/s), 경과 시간(s) → 관절 속도 명령(rad/s).

    정지 감속 시간(설정 safety.stop_decel_s) 동안 직선으로 0까지 줄인다. 근거: D06-4 정지 감속, D08 H-14.
    """
    return np.asarray(v_start, float) * max(0.0, 1 - max(float(t), 0.0) / decel_s)


def interlock_waypoints(q_from, q_goal, segment_ok):
    """출발·목표 관절각(rad) → 차례로 지날 자세들(마지막이 목표) 또는 None(계획 거부).

    쉬기 쪽과 J3를 편 자세 사이에서는 J2를 물린 경유점을 쓴다. 그 밖에는 직선이 segment_ok를 지나면 그대로 간다. 아니면 J4를 먼저 내린다: J4만 내림 → J4를 둔 채 나머지를
    목표로 → J4만 목표로. 내릴 값은 min(출발, 목표 J4), 안 되면 연동 표의 가장 작은 상한까지 낮춘 값이다.
    segment_ok는 안전 층의 구간 판정(interlock_segment_ok)을 인자로 받는다. 근거: D06-3, D06-5, D08 H-04.
    """
    q_from, q_goal = tuple(map(float, q_from)), tuple(map(float, q_goal))
    reverse = q_goal[2] > q_from[2]
    folded, extended = (q_goal, q_from) if reverse else (q_from, q_goal)
    if (folded[2] >= STAGE and folded[1] > SETBACK and extended[2] <= 0
            and folded[0] == extended[0] and folded[3:] == (0., 0., 0.)
            and extended[4:] == (0., 0.)):
        path = [folded]
        for point in ((*folded[:2], STAGE, 0., 0., 0.), (folded[0], SETBACK, STAGE, 0., 0., 0.),
                      (*extended[:3], 0., 0., 0.), extended):
            if point != path[-1]:
                path.append(point)
        # J4만 내리면 화면이 뒤로 접힐 때는 경유각까지 J2를 함께 물린다.
        from eye_level_arm.safety.safety import front_margin_mm
        if len(path) >= 3 and front_margin_mm(path[-2]) <= 0:
            path[-2] = (extended[0], SETBACK, extended[2], 0., 0., 0.)
        if reverse:
            path.reverse()
        return tuple(path[1:]) if all(segment_ok(a, b) for a, b in zip(path, path[1:])) else None
    if segment_ok(q_from, q_goal):
        return (q_goal,)
    lows = []
    for low in (min(q_from[3], q_goal[3]), min(q_from[3], q_goal[3], J4_FLOOR_RAD)):
        if low not in lows:
            lows.append(low)
    for low in lows:
        route = []
        for p in (q_from[:3] + (low,) + q_from[4:], q_goal[:3] + (low,) + q_goal[4:], q_goal):
            if p != (route[-1] if route else q_from):
                route.append(p)
        seq = [q_from, *route]
        if all(segment_ok(a, b) for a, b in zip(seq, seq[1:])):
            return tuple(route)
    return None


@lru_cache(maxsize=256)
def _candidates(eye, gaze, distances):
    from eye_level_arm.control import ik
    from eye_level_arm.control.target import screen_target
    al = CONFIG["alignment"]
    out = []
    if distances == DEFAULT_DISTANCES:
        fit = CONFIG["reference_fit"]
        for name in ("sit", "recline", "scene_stand"):
            q = tuple(np.radians(CONFIG["pose_deg"][name]))
            y, z, angle = ik.panel(q)
            dist, err, tilt = alignment_error((0, y, z), (0, -math.cos(angle), -math.sin(angle)), eye, gaze)
            if (fit["min_m"] <= dist <= fit["max_m"] and abs(err) <= fit["error_mm"]
                    and tilt <= fit["tilt_deg"]):
                out.append((-1, tilt, q))
    for rank, d in enumerate(distances):
        center, rot = screen_target(eye, gaze, d)
        for seed in CONFIG["pose_deg"].values():
            q = ik.solve(center, rot, np.radians(seed))
            if q is None:
                continue
            y, z, angle = ik.panel(q)
            dist, err, tilt = alignment_error((0, y, z), (0, -math.cos(angle), -math.sin(angle)), eye, gaze)
            if al["min_m"] <= dist <= al["max_m"] and abs(err) <= al["error_mm"]:
                out.append((rank, tilt, tuple(map(float, q))))
    # 거리별 IK는 높이 오차를 2 mm 이내로 좁혀 푼다. 장면에서 확인한 서기 각도
    # 실제 눈과 시선 기준으로 다시 검사한다(허용 높이 오차 30 mm).
    if distances == DEFAULT_DISTANCES:
        q = tuple(np.radians(CONFIG["pose_deg"]["scene_stand"]))
        y, z, angle = ik.panel(q)
        dist, err, tilt = alignment_error((0, y, z), (0, -math.cos(angle), -math.sin(angle)), eye, gaze)
        if al["min_m"] <= dist <= al["max_m"] and abs(err) <= al["error_mm"]:
            out.append((len(distances), tilt, q))
    return out


DEFAULT_DISTANCES = tuple(CONFIG["alignment"]["distances_m"])


def _standing_top():
    from eye_level_arm.control.ik import panel
    wrist = CONFIG["joint"]["j4_max_deg"]
    return panel(np.radians([0, 0, -wrist-CONFIG["alignment"]["tilt_deg"], wrist, 0, 0]))[1]


def standing_drop(eye, gaze, *, margin_mm=0.):
    """수평 시선 서기. J2=0, J4 상한, 면 각 −10°에서 가장 높은 중심을 얻는다.

    z = 239+365 cos B−235 sin C−150.9 sin A+14 cos A (mm).
    B=J2, C=J2+J3, A=C+J4. C≥−58°, A≥−10°에서 세 항의 최댓값을 동시에 달성한다.
    """
    s, al = CONFIG["standing"], CONFIG["alignment"]
    if eye[2] < s["eye_min_m"] or gaze[2] > 0:
        return 0.
    required = (eye[2]-_standing_top())*1000 - al["error_mm"]
    if required <= s["max_mm"]:
        required = min(required + margin_mm, s["max_mm"])
    return max(s["default_mm"], required)


def standing_cases(eye, gaze):
    """등록 눈 주위의 앞뒤·높이 세 위치씩에서 실제 보정에 쓸 내림을 계산한다."""
    s = CONFIG["standing"]
    noise = s["observation_noise_m"]
    radius = s["eye_variation_m"] + noise
    # 높이 한도에서 두 관측의 여유를 남긴다. 한도 자체는 standing_drop과 공유한다.
    highest = _standing_top() + (s["max_mm"] + CONFIG["alignment"]["error_mm"])/1000
    upper = min(eye[2]+radius, highest-2*noise-1e-6)
    for dy in (-radius, 0., radius):
        for z in (eye[2]-radius, eye[2], upper):
            point = (eye[0], eye[1]+dy, z)
            drop = standing_drop(point, gaze, margin_mm=s["entry_margin_mm"])
            if drop:
                yield point, drop


def _fits_standing(position, eye, drop):
    y, z, angle = position
    al = CONFIG["alignment"]
    margin = 2*CONFIG["standing"]["observation_noise_m"]
    return bool(al["min_m"]+margin <= math.hypot(y-eye[1], z-eye[2]) <= al["max_m"]-margin
                and abs((z-eye[2])*1000+drop) <= al["error_mm"]-1000*margin
                and abs(math.degrees(angle)) <= al["tilt_deg"])


def can_keep_standing(goal, eye, drop, corrected=None):
    from eye_level_arm.control.ik import panel
    return _fits_standing(panel(goal), eye, drop) or (
        corrected is not None and bool(np.allclose(goal, corrected, atol=1e-9, rtol=0)))


def standing_candidates(eye, drop):
    from eye_level_arm.control.ik import panel
    al = CONFIG["alignment"]
    # 기준 자세, 이어서 수직 화면과 J4 한계에 맞춘 후보. 마지막은 높이 한계점.
    yield tuple(np.radians(CONFIG["pose_deg"]["scene_stand"]))
    target = eye[2] - drop/1000
    wrist = CONFIG["joint"]["j4_max_deg"]
    for b in (-6, -4, -2, 0, 2, -8, -10, 4, -14, *range(-11, -36, -1)):
        # 낮은 눈에서는 수직 화면 후보가 거리 하한에 걸린다. 기대기에서 J4 이동도 줄인다.
        tilts = (CONFIG["reference_fit"]["tilt_deg"],) if b == -14 else ()
        for tilt in (*tilts, 0., -al["tilt_deg"]+1e-9):
            v = (.239+.365*math.cos(math.radians(b))-.1509*math.sin(math.radians(tilt))
                 +.014*math.cos(math.radians(tilt))-target)/.235
            c = max(tilt-wrist, math.degrees(math.asin(max(-1.,min(1.,v)))))
            yield tuple(np.radians([0,b,c-b,tilt-c,0,0]))


    yield tuple(np.radians(CONFIG["standing"]["short_wrist_deg"]))


def distance_limited_standing(eye):
    """J2, J2+J3, 화면각의 격자를 좁혀 거리와 높이를 함께 만족하는 후보를 찾는다."""
    from eye_level_arm.control.ik import PIVOTS, PANEL
    al, j, s = CONFIG["alignment"], CONFIG["joint"], CONFIG["standing"]
    offsets = np.diff(np.array([*PIVOTS, PANEL]), axis=0)
    bounds = [(j["j2_min_deg"], j["j2_max_deg"]),
              (-al["tilt_deg"]-j["j4_max_deg"], al["tilt_deg"]-j["j4_min_deg"]),
              (-al["tilt_deg"]+1e-9, al["tilt_deg"]-1e-9)]

    def search(axes):
        b,c,a = np.ix_(*axes)
        y,z = PIVOTS[0]
        for ang,(dy,dz) in zip((b,c,a),offsets):
            sn,cs = np.sin(np.radians(ang)),np.cos(np.radians(ang))
            y = y + dy*cs - dz*sn
            z = z + dy*sn + dz*cs
        d = np.hypot(y-eye[1],z-eye[2])
        need = np.maximum(s["default_mm"], (eye[2]-z)*1000-al["error_mm"])
        valid = ((d >= al["min_m"]) & (d <= al["max_m"]) &
                 (need <= s["max_mm"]) & ((z-eye[2])*1000+need <= al["error_mm"]) &
                 (c-b >= j["j3_operating_min_deg"]) & (c-b <= j["j3_operating_max_deg"]) &
                 (a-c >= j["j4_min_deg"]) & (a-c <= j["j4_max_deg"]))
        idx = np.nonzero(valid)
        order = np.lexsort((np.abs(d[idx]-.6),np.abs(a.ravel()[idx[2]]),need[idx]))
        for k in order[:16]:
            yield tuple(axis[ix[k]] for axis,ix in zip(axes,idx))

    candidates = list(search([np.linspace(lo,hi,round(hi-lo)+1) for lo,hi in bounds]))
    if not candidates:
        return
    for step in (1.,.1,.01,.001,.0001,.00001):
        axes = [np.unique(np.clip(v+np.arange(-10,11)*step/10,lo,hi))
                for v,(lo,hi) in zip(candidates[0],bounds)]
        candidates[:0] = list(search(axes))
    from eye_level_arm.control.ik import panel
    for b,c,a in dict.fromkeys(candidates):
        q = tuple(np.radians([0,b,c-b,a-c,0,0]))
        y,z,t = panel(q)
        if al["min_m"] <= math.hypot(y-eye[1],z-eye[2]) <= al["max_m"] and abs(math.degrees(t)) <= al["tilt_deg"]:
            yield max(s["default_mm"], (eye[2]-z)*1000-al["error_mm"]), q


def standing_entry(plan, eye, drop, *, cases=()):
    """5 ms마다 동기 사다리꼴과 옆면 사슬을 계산해 마지막 이탈 다음 시각을 찾는다."""
    from eye_level_arm.control.ik import PANEL, PIVOTS
    al = CONFIG["alignment"]
    links = np.diff([*PIVOTS, PANEL], axis=0)
    points = (plan.q_from, *plan.waypoints, plan.q_goal)
    first = total = sum(plan.durations_s)
    for start, end, duration in reversed(list(zip(points, points[1:], plan.durations_s))):
        total -= duration
        limits = _progress_limits(start, end)
        if limits is None:
            first = total
            continue
        v, a = limits
        base = trapezoid_duration(start, end)
        ramp = min(v/a, base/2)
        t = np.arange(0., duration, .005)
        u = t * (base/duration)
        progress = np.where(u < ramp, .5*a*u*u, np.where(
            u <= base-ramp, a*ramp*(u-.5*ramp), 1-.5*a*(base-u)**2))
        angles = np.cumsum(start[1:4] + progress[:, None]*np.subtract(end[1:4], start[1:4]), axis=1)
        c, sn = np.cos(angles), np.sin(angles)
        y = PIVOTS[0][0] + c@links[:,0] - sn@links[:,1]
        z = PIVOTS[0][1] + sn@links[:,0] + c@links[:,1]
        outside_mask = np.zeros(len(t), dtype=bool)
        for point, offset in cases or ((eye, drop),):
            d = np.hypot(y-point[1], z-point[2])
            outside_mask |= ((d < al["min_m"]) | (d > al["max_m"]) |
                             (np.abs((z-point[2])*1000+offset) > al["error_mm"]))
        outside = np.flatnonzero(outside_mask)
        if outside.size:
            return min(first, total + (outside[-1]+1)*.005)
        first = total
    return max(0., first)


def plan_move(q_from, eye, gaze, segment_ok=None, ratio_fn=None, distances=DEFAULT_DISTANCES,
              *, replay_legacy=False) -> MovePlan:
    """R-01·02를 지키는 해 중 R-14 만족을 우선하고 대체안의 면 오차를 기록한다."""
    from eye_level_arm.interfaces import MovePlan
    q_from = tuple(map(float, q_from))
    def priority(candidate):
        rank, tilt, q = candidate
        return (tilt > CONFIG["alignment"]["tilt_deg"], rank if tilt <= CONFIG["alignment"]["tilt_deg"] else tilt, tilt, sum(abs(x-y) for x,y in zip(q, q_from)))
    valid = segment_ok or static_segment_ok
    failure = MovePlan("no_solution", None, q_from=q_from, reason="R-01·02 만족 해 없음")
    drop = standing_drop(eye, gaze, margin_mm=CONFIG["standing"]["entry_margin_mm"])
    if drop > CONFIG["standing"]["max_mm"]:
        return MovePlan("no_solution", None, q_from=q_from, reason="서기 기준선 한도 초과")
    if drop:
        from eye_level_arm.control.ik import panel
        choices = []
        al = CONFIG["alignment"]
        for q in standing_candidates(eye, drop):
            y,z,a = panel(q)
            dist = math.hypot(y-eye[1], z-eye[2])
            err = abs((z-eye[2])*1000+drop)
            if (al["min_m"] <= dist <= al["max_m"] and err <= al["error_mm"]+1e-8
                    and abs(math.degrees(a)) <= al["tilt_deg"]):
                choices.append((drop, abs(math.degrees(a)), q))
        s = CONFIG["standing"]
        cases = () if replay_legacy else tuple(standing_cases(eye, gaze))
        robust = set()
        reserve = s["eye_variation_m"] + 2*s["observation_noise_m"]

        def priority_standing(choice):
            goal = choice[2]
            pos = panel(goal)
            dist = math.hypot(pos[0]-eye[1], pos[1]-eye[2])
            if replay_legacy:  # 이전 기록의 등록 목표각을 검증할 때만 사용한다.
                if (abs((pos[1]-eye[2])*1000+drop) > al["error_mm"]-1000*reserve
                        or not al["min_m"]+reserve <= dist <= al["max_m"]-reserve):
                    return 2
            elif all(_fits_standing(pos, point, offset) for point, offset in cases):
                robust.add(goal)
            else:
                return 2
            fit = CONFIG["reference_fit"]
            return 0 if fit["min_m"]+reserve <= dist <= fit["max_m"]-reserve else 1

        choices.sort(key=priority_standing)
        if not choices:
            for needed,q in sorted(distance_limited_standing(eye), key=lambda v: v[0]):
                if needed <= CONFIG["standing"]["max_mm"] and abs(
                        (panel(q)[1]-eye[2])*1000+needed) <= al["error_mm"]:
                    choices.append((needed, al["tilt_deg"], q))
    else:
        choices = sorted(_candidates(tuple(eye), tuple(gaze), tuple(distances)), key=priority)
    # R-03의 시간 우선순위는 쉬기 출발에 적용하지 않는다.
    rest = tuple(math.radians(CONFIG["rest"][f"j{k}_deg"]) for k in range(1, 7))
    timed_stand = drop and q_from != rest
    budget = CONFIG["standing"]["entry_budget_s"]
    def entry_cost(plan, offset):
        nominal = standing_entry(plan, eye, offset)
        if not robust:
            return nominal
        if tuple(plan.q_goal) not in robust:
            return nominal + s["replan_s"]
        worst = standing_entry(plan, eye, offset, cases=cases)
        return max(nominal, budget + (worst - s["entry_worst_s"]))

    deferred = []
    best = None
    for rank, tilt, goal in choices:
        route = interlock_waypoints(q_from, goal, valid)
        if route is None:
            failure = MovePlan("blocked", goal, q_from=q_from, reason="연동 또는 정지 토크 한도")
            continue
        if drop:
            rank = math.ceil(rank*1e6)/1e6
        if timed_stand:
            preview = plan_route(q_from, route, valid)
            if preview.result != "ok":
                failure = preview
                continue
            estimate = entry_cost(preview, rank)
            if estimate > budget:
                deferred.append((estimate, rank, route))
                continue
        plan = plan_route(q_from, route, valid, ratio_fn, result_goal=goal)
        if plan.result != "ok":
            failure = plan
            continue
        if not drop:
            if tilt > CONFIG["alignment"]["tilt_deg"]:
                plan.reason = f"R-14 만족 경로 없음 · 최소 면 오차 {tilt:.2f}°"
            return plan
        plan.drop_mm = rank
        if not timed_stand:
            return plan
        actual = entry_cost(plan, rank)
        if actual <= budget:
            return plan
        if best is None or actual < best[0]:
            best = actual, plan
    # 토크 검사로 시간이 늘어날 수 있다. 더 빠를 가능성이 있는 경로만 추가 검사한다.
    for estimate, rank, route in sorted(deferred, key=lambda x: x[0]):
        if best and estimate >= best[0]:
            break
        plan = plan_route(q_from, route, valid, ratio_fn)
        if plan.result != "ok":
            failure = plan
            continue
        plan.drop_mm = rank
        actual = entry_cost(plan, rank)
        if best is None or actual < best[0]:
            best = actual, plan
    if best:
        return best[1]
    return failure


def plan_route(q_from, points, segment_ok, ratio_fn=None, scale=1.0, result_goal=None):
    """출발 자세와 차례로 지날 자세들 → 구간 검사·시간을 붙인 MovePlan. 이동·하강·되돌림이 같은 함수로 계획한다.

    segment_ok(a, b)는 안전 층의 구간 판정(연동·여섯 축 등)을 묶어 받는다. 구간 시간은 속도 비율 scale의 사다리꼴과
    정지 토크 검사(ratio_fn이 있으면) 가운데 긴 쪽이다. 구간 판정을 못 지키면 "blocked", 정지 토크로 못 늘리면 "torque".
    """
    from eye_level_arm.interfaces import MovePlan
    seq = [tuple(map(float, q_from))]
    for p in points:                       # 같은 자세가 이어지면 하나로 줄인다(길이 0 구간 없음)
        if tuple(map(float, p)) != seq[-1]:
            seq.append(tuple(map(float, p)))
    if len(seq) == 1:
        seq.append(seq[0])                 # 움직일 것이 없으면 짧은 제자리 구간 하나
    goal = seq[-1] if result_goal is None else result_goal
    if not all(segment_ok(a, b) and static_segment_ok(a, b) for a, b in zip(seq, seq[1:])):
        return MovePlan("blocked", goal, q_from=seq[0])
    durations = []
    for a, b in zip(seq, seq[1:]):
        dur = max(trapezoid_duration(a, b, scale), MIN_SEGMENT_S)
        if ratio_fn is not None:
            need = stop_checked_duration(a, b, ratio_fn)
            if need is None:
                return MovePlan("torque", goal, q_from=seq[0])
            dur = max(dur, need[0])
        durations.append(dur)
    return MovePlan("ok", goal, q_from=seq[0], waypoints=tuple(seq[1:-1]), durations_s=tuple(durations))


@lru_cache(maxsize=1)
def verified_returns():
    """오프라인 간격·전원 검사로 선택한 병행 경로만 쓴다. 인접 자세로 외삽하지 않는다."""
    import csv
    with DEFAULT_CONFIG.with_name("return_samples.csv").open(encoding="utf-8") as f:
        return {tuple(math.radians(float(x)) for x in row[:6]): math.radians(float(row[6]))
                for row in list(csv.reader(f))[1:]}


@lru_cache(maxsize=1)
def rechecked_returns():
    """저장한 rad 값을 그대로 비교한다. 표 밖 관절각에 인접 경로를 복사하지 않는다."""
    import csv
    entries = {}
    for filename in ("return_recheck.csv", "return_decimal.csv"):
        with DEFAULT_CONFIG.with_name(filename).open(encoding="utf-8") as f:
            rows = csv.reader(f)
            next(rows)
            for row in rows:
                key = tuple(map(float, row[1:7]))
                if key in entries:
                    raise ValueError(f"중복 복귀 자세 {row[0]}")
                entries[key] = (bool(int(row[7])), float(row[8]), float(row[9]) if row[9] else None)
    return entries


def return_points(q_from, rest, segment_ok, combined=None, stage_j2=None):
    """J1 유지, 손목 정렬 → J4 0° → J2를 물리며 접기 → J2 → 느린 안착."""
    q = tuple(map(float, q_from))
    goal = (q[0], *rest[1:])
    if q == goal:
        return ()
    first = None
    if combined is None:
        if q in rechecked_returns():
            combined,stage_j2,first = rechecked_returns()[q]
        else:
            stage_j2 = verified_returns().get(q)
            combined = stage_j2 is not None
    start = q
    if first is not None:
        q = (q[0],first,*q[2:])
    points = [(*q[:4], 0., 0.), (*q[:3], 0., 0., 0.)]
    if combined:
        points = points[1:]
    if q[2] < STAGE:
        points.append((q[0], min(q[1], SETBACK), STAGE, *goal[3:]))
    if first is not None:
        points.insert(0,q)
    shoulder = goal[1] if stage_j2 is None else stage_j2
    points.extend([(goal[0], shoulder, STAGE, *goal[3:]), goal])
    seq = [start]
    for p in points:
        if p != seq[-1]:
            if not segment_ok(seq[-1], p):
                return None
            seq.append(p)
    return tuple(seq[1:])


def plan_descent(q_from, rest, segment_ok, ratio_fn):
    """검사한 손목 출발만 승인한다. 계획이 성립해도 실제 간격의 보장은 아니다."""
    from eye_level_arm.interfaces import MovePlan
    start = tuple(q_from)
    plan = candidate_descent(start, rest, segment_ok, ratio_fn)
    if plan.result == "ok" and start not in verified_returns() and start not in rechecked_returns():
        if start[4] or start[5]:
            return MovePlan("blocked", None, q_from=start, reason="손목 복귀 간격·전원 미확인")
        if start[0] and plan.waypoints:
            from eye_level_arm.safety.scene_gap import yaw_path_clear
            limits = CONFIG["safety"]
            if not yaw_path_clear((start,*plan.waypoints),plan.durations_s,
                                  limits["item_gap_m"],limits["person_gap_m"]):
                return MovePlan("blocked", None, q_from=start, reason="회전 복귀 장면 간격 부족")
    return plan


def candidate_descent(q_from, rest, segment_ok, ratio_fn, *, combined=None, stage_j2=None):
    """오프라인 검산용. 연동·토크·시간만 검사하며 이 결과만으로 실행하지 않는다."""
    from eye_level_arm.interfaces import MovePlan
    start = tuple(q_from)
    points = return_points(start, rest, segment_ok, combined, stage_j2)
    if points is None:
        return MovePlan("blocked", None, q_from=start, reason="하강 경로 거부")
    if not points:
        return MovePlan("ok", start, q_from=start, durations_s=(POWER["pad_hold_s"],), reason="이미 안착")
    durations = []
    for a, b in zip((start, *points), points):
        t = trapezoid_duration(a, b, descent=True)
        if not static_segment_ok(a, b) or stop_ratio_along(
                a, b, ratio_fn, points=math.ceil(t / .05) + 1, descent=True) > CONFIG["drive"]["stop_ratio_max"]:
            return MovePlan("torque", None, q_from=start, reason="정지 또는 감속 토크 초과")
        durations.append(t)
    durations.append(POWER["pad_hold_s"])
    if sum(durations) > POWER["descent_s"]:
        return MovePlan("blocked", None, q_from=start, reason="하강 시간 초과")
    return MovePlan("ok", points[-1], q_from=start, waypoints=points, durations_s=tuple(durations))


def route_command(q_from, points, durations, t, descent=False) -> np.ndarray:
    """출발 자세, 차례로 지날 자세들, 구간 시간(s), 경과 시간(s) → 관절 명령(rad). 구간마다 멈추는 사다리꼴(같은 시간 함수)."""
    seq = [np.asarray(q_from, float), *[np.asarray(p, float) for p in points]]
    durations = list(durations)
    if len(durations) != len(seq) - 1 or not all(math.isfinite(d) and d > 0 for d in durations):
        raise ValueError("구간 시간은 구간 수만큼의 유한한 양수여야 한다")
    if not all(np.all(np.isfinite(q)) and q.shape == (6,) for q in seq) or not math.isfinite(t):
        raise ValueError("관절각과 시각은 유한한 값이어야 한다")
    # 승인한 끝점은 보간으로 다시 만들지 않는다. J2 +20° 경계의 반올림 초과를 막는다.
    if t >= sum(durations):
        return seq[-1].copy()
    for a, b, dur in zip(seq, seq[1:], durations):
        if t == dur:
            return b.copy()
        if t < dur:
            base = trapezoid_duration(a, b, descent=descent)
            scale = base / dur if dur > 0 and base > 0 else 1.0
            s, _ = trapezoid_state(a, b, t, scale, descent)
            return a + (b - a) * s
        t -= dur
    return seq[-1].copy()


def joint_command(q_from, q_goal, t) -> np.ndarray:
    """이동 시작·목표(rad), 경과 시간(s) → 관절 명령(rad). 사다리꼴 최소 시간(R-03, D06-5)."""
    a, b = np.asarray(q_from, float), np.asarray(q_goal, float)
    return a + (b - a) * trapezoid_progress(a, b, t)


def alignment_error(screen_center, screen_normal, eye, gaze) -> tuple:
    """화면 가운데(m)·법선, 눈(m)·시선 → (눈–화면 거리 m, 기준선 오차 mm, 화면 면 오차 °).

    기준선 오차는 시선에 수직인 위쪽 방향 성분(D03 R-02: 시선이 위로 기울면 시선 선에서 벗어난 거리)이다.
    """
    c, n, e, g = (np.asarray(v, float) for v in (screen_center, screen_normal, eye, gaze))
    from eye_level_arm.control.target import effective_gaze
    g = effective_gaze(g)
    d = c - e
    up = np.array([0.0, -g[2], g[1]]) if abs(g[0]) < 1e-9 else np.cross(np.cross(g, [0, 0, 1.0]), g)
    up = up / np.linalg.norm(up)
    err_mm = float(d @ up) * 1000
    face = math.degrees(math.acos(max(-1.0, min(1.0, float(-n @ g) / np.linalg.norm(n)))))
    return float(np.linalg.norm(d)), err_mm, face
