"""길을 계획하고 매 걸음 관절 명령을 만든다. D06-6 모듈 표대로 만든 빈 틀(9일차). time_profile, 사다리꼴 이동 시간, 정지 감속, 연동 경유점(interlock_waypoints)만 구현했고 나머지는 10일차에 채운다."""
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


def plan_move(q_from, eye, gaze) -> MovePlan:
    """현재 관절각, 눈, 시선 → 목표 관절각과 결과(ok·해 없음·토크 초과·길 막힘)

    Args:
        q_from: 출발 관절각 6개(rad).
        eye: 눈 위치 x·y·z (m).
        gaze: 시선 방향 단위벡터.

    Returns:
        목표 관절각과 결과(ok·해 없음·토크 초과·길 막힘).

    단위: m, rad. 근거: D06-5 TR-15·16·19, R-08·R-10, R-13.
    """
    raise NotImplementedError


def joint_command(q_from, q_goal, t) -> np.ndarray:
    """이동 시작·목표, 경과 시간 → 관절 명령

    Args:
        q_from: 출발 관절각 6개(rad).
        q_goal: 목표 관절각 6개(rad).
        t: 시각 또는 경과 시간(s).

    Returns:
        구동 층에 전달할 관절 명령 배열.

    단위: rad, s. 근거: R-03, D08-D09 기획안 5절.
    """
    raise NotImplementedError


def alignment_error(screen_center, screen_normal, eye, gaze) -> tuple:
    """화면 자세, 눈, 시선 → (눈–화면 거리 m, 기준선 오차 mm, 화면 면 오차 deg)

    Args:
        screen_center: 화면 가운데 위치 x·y·z (m).
        screen_normal: 화면 법선 단위벡터.
        eye: 눈 위치 x·y·z (m).
        gaze: 시선 방향 단위벡터.

    Returns:
        (눈–화면 거리 m, 기준선 오차 mm, 화면 면 오차 deg).

    단위: m, mm, deg. 근거: R-01, R-02, R-14.
    """
    raise NotImplementedError
