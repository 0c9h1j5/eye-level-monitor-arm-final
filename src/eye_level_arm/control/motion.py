"""길을 계획하고 매 걸음 관절 명령을 만든다. D06-6 모듈 표대로 만든 빈 틀(9일차). time_profile과 연동 경유점(interlock_waypoints)만 구현했고 나머지는 10일차에 채운다."""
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


def time_profile(duration_s=T_MOVE) -> tuple:
    """D06-5 이동 시간 배분에 따른 minimum jerk 진행률. 회귀 장면은 시간을 따로 준다."""
    t = np.linspace(0, duration_s, round(duration_s / DT) + 1)
    u = t / duration_s
    return t, 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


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
