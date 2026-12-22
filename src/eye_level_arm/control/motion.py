"""길을 계획하고 매 걸음 관절 명령을 만든다(D06-5·D06-6). 사다리꼴 시간 함수, 연동 경유점, 정지 토크 검사, 계획(plan_move)과 명령(route_command)이 같은 시간 함수를 쓴다."""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np

from eye_level_arm.config import load_config

if TYPE_CHECKING:
    from eye_level_arm.interfaces import MovePlan


CONFIG = load_config()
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


def _progress_limits(q_from, q_goal, scale=1.0):
    d = np.abs(np.asarray(q_goal, float) - np.asarray(q_from, float))
    moving = d > 0
    if not moving.any():
        return None
    # 시간을 1/scale배로 늘리면 속도는 scale배, 가속은 scale²배가 된다
    return np.min(SPEED_RAD[moving] * scale / d[moving]), np.min(ACCEL_RAD[moving] * scale ** 2 / d[moving])


def trapezoid_duration(q_from, q_goal, scale=1.0) -> float:
    """출발·목표 관절각(rad) → 모든 관절이 같은 진행률로 움직이는 사다리꼴 속도의 최소 시간(s).

    진행률의 속도·가속 한도는 관절마다 (명령 한도 ÷ 이동각)의 최솟값이다. 최고 속도에 닿기 전에 반을
    지나면 삼각형이 된다. 근거: D06-5, R-03.
    """
    lim = _progress_limits(q_from, q_goal, scale)
    if lim is None:
        return 0.0
    v, a = lim
    if v * v / a >= 1:
        return 2 * math.sqrt(1 / a)
    return 1 / v + v / a


def trapezoid_progress(q_from, q_goal, t, scale=1.0) -> float:
    """출발·목표 관절각(rad), 경과 시간(s) → 진행률 0~1 (trapezoid_duration과 같은 사다리꼴)."""
    return trapezoid_state(q_from, q_goal, t, scale)[0]


def trapezoid_state(q_from, q_goal, t, scale=1.0) -> tuple:
    """진행률과 진행률 속도(1/s). 계획과 명령, 정지 토크 검사가 같은 시간 함수를 쓴다."""
    lim = _progress_limits(q_from, q_goal, scale)
    if lim is None:
        return 1.0, 0.0
    v, a = lim
    total = trapezoid_duration(q_from, q_goal, scale)
    t = min(max(float(t), 0.0), total)
    ta = min(v / a, total / 2)
    vp = a * ta
    if t < ta:
        return 0.5 * a * t * t, a * t
    if t <= total - ta:
        return 0.5 * a * ta * ta + vp * (t - ta), vp
    return 1 - 0.5 * a * (total - t) ** 2, a * (total - t)


def stop_ratio_along(q_from, q_goal, ratio_fn, scale=1.0, points=None) -> float:
    """사다리꼴 경로를 points개 점으로 나눠, 각 점에서 정지할 때 J2~J4 필요 토크 × 여유 ÷ 전류 한도의 최댓값.

    ratio_fn(q_rad, v_rad_s)는 세 관절의 비율을 돌려준다(연결 층의 동역학 모델을 인자로 받는다).
    """
    points = points or CONFIG["drive"]["path_check_points"]
    total = trapezoid_duration(q_from, q_goal, scale)
    a, b = np.asarray(q_from, float), np.asarray(q_goal, float)
    worst = 0.0
    for t in np.linspace(0, total, points):
        s, sd = trapezoid_state(a, b, t, scale)
        worst = max(worst, float(np.max(ratio_fn(a + (b - a) * s, (b - a) * sd))))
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

    직선이 segment_ok를 지나면 그대로 간다. 아니면 J4를 먼저 내린다: J4만 내림 → J4를 둔 채 나머지를
    목표로 → J4만 목표로. 내릴 값은 min(출발, 목표 J4), 안 되면 연동 표의 가장 작은 상한까지 낮춘 값이다.
    segment_ok는 안전 층의 구간 판정(interlock_segment_ok)을 인자로 받는다. 근거: D06-3, D06-5, D08 H-04.
    """
    q_from, q_goal = tuple(map(float, q_from)), tuple(map(float, q_goal))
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


def plan_move(q_from, eye, gaze, segment_ok=None, ratio_fn=None, distances=(0.60, 0.63, 0.57, 0.66, 0.54, 0.68, 0.52)) -> MovePlan:
    """현재 관절각(rad), 눈(m), 시선 → MovePlan(목표·지날 자세·구간 시간).

    화면 목표(target.screen_target)를 거리 후보 순서로 역기구학(ik.solve)에 넣어 첫 해를 쓴다. 길은 interlock_waypoints
    (segment_ok는 안전 층의 구간 판정을 인자로 받는다), 구간 시간은 ratio_fn이 있으면 stop_checked_duration, 없으면
    사다리꼴 최소 시간이다. 해가 없으면 "no_solution", 길이 없으면 "blocked", 정지 토크로 못 늘리면 "torque"다.
    근거: D06-5, R-01~03, D06-4 정지 감속.
    """
    from eye_level_arm.control import ik
    from eye_level_arm.control.target import screen_target
    from eye_level_arm.interfaces import MovePlan
    q_from = tuple(map(float, q_from))
    goal = None
    # 시작값: 지금 자세, 자세 기준각들(설정 pose_deg)과 쉬는 자세. 거리 후보는 기준 범위(0.50~0.70 m) 안쪽에서 고른다
    seeds = [np.asarray(q_from, float)] + [np.radians(v) for v in CONFIG["pose_deg"].values()]
    for d in distances:
        center, rot = screen_target(eye, gaze, d)
        tilt = math.atan2(-rot[2, 1], -rot[1, 1])
        found = [sol for sol in (ik.solve(center, rot, seed) for seed in seeds) if sol is not None]
        if found:
            # 화면이 눈을 가장 바로 보는 해(기울기 오차 최소), 같으면 지금 자세에 가까운 해
            best = min(found, key=lambda q: (round(abs(ik.panel(q)[2] - tilt), 3), float(np.abs(q - np.asarray(q_from)).sum())))
            goal = tuple(map(float, best))
            break
    if goal is None:
        return MovePlan("no_solution", None, q_from=q_from)
    route = interlock_waypoints(q_from, goal, segment_ok) if segment_ok else (goal,)
    if route is None:
        return MovePlan("blocked", goal, q_from=q_from)
    return plan_route(q_from, route, segment_ok or (lambda a, b: True), ratio_fn, 1.0, goal)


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
    if not all(segment_ok(a, b) for a, b in zip(seq, seq[1:])):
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


def return_points(q_from, rest, segment_ok):
    """하강 경유점: 손목(J5·J6)을 먼저 0°로 → 연동을 지키는 길로 쉬는 자세(J1은 그대로). 정전 복귀 경로와 같은 순서다."""
    q = tuple(map(float, q_from))
    align = q[:4] + (0.0, 0.0)
    goal = (q[0], *[float(v) for v in rest[1:]])
    route = interlock_waypoints(align, goal, segment_ok)
    if route is None:
        return None
    return ((align,) if align != q else ()) + tuple(route)


def route_command(q_from, points, durations, t) -> np.ndarray:
    """출발 자세, 차례로 지날 자세들, 구간 시간(s), 경과 시간(s) → 관절 명령(rad). 구간마다 멈추는 사다리꼴(같은 시간 함수)."""
    seq = [np.asarray(q_from, float), *[np.asarray(p, float) for p in points]]
    durations = list(durations)
    if len(durations) != len(seq) - 1 or not all(math.isfinite(d) and d > 0 for d in durations):
        raise ValueError("구간 시간은 구간 수만큼의 유한한 양수여야 한다")
    if not all(np.all(np.isfinite(q)) and q.shape == (6,) for q in seq) or not math.isfinite(t):
        raise ValueError("관절각과 시각은 유한한 값이어야 한다")
    for a, b, dur in zip(seq, seq[1:], durations):
        if t <= dur:
            base = trapezoid_duration(a, b)
            scale = base / dur if dur > 0 and base > 0 else 1.0
            s, _ = trapezoid_state(a, b, t, scale)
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
    g = g / np.linalg.norm(g)
    d = c - e
    up = np.array([0.0, -g[2], g[1]]) if abs(g[0]) < 1e-9 else np.cross(np.cross(g, [0, 0, 1.0]), g)
    up = up / np.linalg.norm(up)
    err_mm = float(d @ up) * 1000
    face = math.degrees(math.acos(max(-1.0, min(1.0, float(-n @ g) / np.linalg.norm(n)))))
    return float(np.linalg.norm(d)), err_mm, face
