"""큰 접힘 관절 연동과 J3 운전 상한(D06-3, D08 H-04, 2026-12-22 확정).

경계 표는 docs/reference/final/mujoco_results.json의 j3_soft_limit_56_6(J3 +56.6°, J5 0°에서 간섭 없는 J4 최대)다.
"""
import itertools
import math

import numpy as np
import pytest

from eye_level_arm.config import load_config
from eye_level_arm.control.motion import interlock_waypoints
from eye_level_arm.safety.safety import (interlock_ok, interlock_segment_ok, j4_interlock_max_deg, normal_goal,
                                         normal_route)

CFG = load_config()
JOINT, IL = CFG["joint"], CFG["interlock"]
REST = tuple(CFG["rest"][f"j{k}_deg"] for k in range(1, 7))
TOL = IL["tol_deg"]

# 받침을 높이기 전 장면 키프레임(걸쇠 안쪽면 설치). 새 기준각은 config [pose_deg]이고 test_pose_routes.py가 본다. 작업 자세는 캡처용 표시 자세다
POSES = {
    "sit": (0, -35, 47.8, -22.5, 0, 0),
    "recline": (0, 20, -31.7, 36, 0, 0),
    "stand": (0, -16, -41.7, 48, 0, 0),
    "rest": REST,
    "work": (0, 10, 15, -25, 0, 0),
}


def rad(q_deg):
    return tuple(math.radians(v) for v in q_deg)


def test_config_separates_mechanical_range_and_operating_limit():
    assert JOINT["j3_max_deg"] == 58.5                       # 기구 범위는 그대로
    assert JOINT["j3_operating_max_deg"] == 56.6 == REST[2]  # 운전 상한 = 쉬는 자세 J3
    assert IL["j2_deg"] == sorted(IL["j2_deg"])
    assert (IL["j2_deg"][0], IL["j2_deg"][-1]) == (JOINT["j2_min_deg"], JOINT["j2_max_deg"])
    assert len(IL["j2_deg"]) == len(IL["j4_max_deg"])
    assert REST[1:4] == (20, 56.6, 0)


@pytest.mark.parametrize("j2,limit", [
    (20, 0), (15, 0), (10.000001, 0), (10, 0),   # 표본 위는 이웃 두 구간 중 작은 값
    (9.9, 4), (5, 4), (0, 4), (-0.1, 6), (-5, 6), (-10, 6),
    (-15, 7), (-20, 7), (-27.5, 8), (-35, 8),
    (25, 0), (-40, 8),                           # 범위 밖은 끝 표본으로 자른다
])
def test_j4_limit_uses_smaller_neighbour_between_samples(j2, limit):
    assert j4_interlock_max_deg(j2) == limit


def test_rest_pose_on_both_boundaries_is_accepted():
    assert interlock_ok(rad(REST)) and normal_goal(rad(REST))
    assert normal_goal(np.radians(REST))
    # 부동소수 오차: 계산된 쉬는 자세가 경계보다 아주 조금 커도 받는다
    for k, eps in ((2, 1e-12), (3, 1e-12), (2, math.radians(TOL / 2)), (3, math.radians(TOL / 2))):
        q = list(rad(REST))
        q[k] += eps
        assert normal_goal(q), (k, eps)


@pytest.mark.parametrize("q_deg,ok", [
    ((0, 20, 56.6, 0.5, 0, 0), False),             # J2 +20에서 J4 0° 위는 받침 패드 쪽
    ((0, 20, 56.6, -43, 0, 0), True),
    ((0, 20, 56.6 + 2e-6, -43, 0, 0), False),      # 운전 상한 바로 밖(허용 오차 1e-6° 밖)
    ((0, 20, 58.5, -10, 0, 0), False),             # 기구 상한은 운전에서 쓰지 않는다
    ((0, 0, 58.0, -43, 0, 0), False),
    ((0, -35, 56.6, 8, 0, 0), True),
    ((0, -35, 56.6, 8.5, 0, 0), False),
    ((0, 0, 50, 4, 0, 0), True),
    ((0, 0, 50, 4.5, 0, 0), False),
    ((0, 20, 41.1, 48, 0, 0), True),               # J3 +41.1° 이하면 J4 +48°도 받는다
    ((0, 20, 41.2, 48, 0, 0), False),
    ((0, 20, 41.2, 48, 90, 0), False),             # |J5| ≥ 88° 예외는 쓰지 않는다
    ((0, -35, 41.2, 48, -93, 0), False),
    ((0, 20, -164.2, 48, 0, 0), False),            # 기구 하한이지만 운전 하한 −85° 밖(2026-12-22 확정)
    ((0, 20, -85, 48, 0, 0), True),
    ((0, 20, -85.01, 48, 0, 0), False),
])
def test_interlock_boundary(q_deg, ok):
    assert interlock_ok(rad(q_deg)) is ok
    assert normal_goal(rad(q_deg)) is ok


@pytest.mark.parametrize("name", POSES)
def test_representative_poses_pass(name):
    assert normal_goal(rad(POSES[name]))


def test_segment_check_finds_violation_between_valid_ends():
    # 두 끝은 지키지만 J3가 +41.1°를 지날 때 J4가 아직 +5.8°라 받침 쪽 경계(J2 +20에서 0°)를 넘는다
    a, b = rad((0, 20, 30, 10, 0, 0)), rad(REST)
    assert normal_goal(a) and normal_goal(b)
    assert not interlock_segment_ok(a, b)
    route = interlock_waypoints(a, b, interlock_segment_ok)
    np.testing.assert_allclose(np.degrees(route[0]), (0, 20, 30, 0, 0, 0), atol=1e-12)   # J4 먼저 내림
    assert route[-1] == b and normal_route(a, route)


def test_segment_check_splits_at_j2_samples():
    # J3 +50 → +41(끝은 연동 구간 밖)으로 가며 J2가 커지면, J3가 +41.1°를 지나기 직전 J2가 +10° 위라 경계가 0°다
    assert not interlock_segment_ok(rad((0, -35, 50, 4, 0, 0)), rad((0, 20, 41, 4, 0, 0)))
    assert not interlock_segment_ok(rad((0, -35, 50, 4, 0, 0)), rad((0, 11, 41, 4, 0, 0)))   # J2 +10.49°에서 넘음
    assert interlock_segment_ok(rad((0, -35, 50, 4, 0, 0)), rad((0, 9, 41, 4, 0, 0)))        # J2 +8.9°, 경계 +4°
    assert interlock_segment_ok(rad((0, -35, 50, 0, 0, 0)), rad(REST))


def test_segment_check_rejects_invalid_end():
    assert not interlock_segment_ok(rad(REST), rad((0, 20, 58.5, -10, 0, 0)))
    assert not normal_route(rad(REST), ())


@pytest.mark.parametrize("a,b", list(itertools.permutations(POSES, 2)))
def test_transitions_between_representative_poses_are_planned(a, b):
    q_from, q_goal = rad(POSES[a]), rad(POSES[b])
    route = interlock_waypoints(q_from, q_goal, interlock_segment_ok)
    assert route is not None and route[-1] == q_goal
    assert normal_route(q_from, route)
    for p in route:
        assert normal_goal(p)


def test_recline_to_rest_lowers_j4_first():
    # 기대기(J4 +36°) → 쉬기: 직선이면 J3가 +41.1°를 지날 때 J4가 +6.3°라 받침 쪽 경계를 넘는다
    q_from, q_goal = rad(POSES["recline"]), rad(REST)
    assert not interlock_segment_ok(q_from, q_goal)
    route = interlock_waypoints(q_from, q_goal, interlock_segment_ok)
    first = np.degrees(route[0])
    np.testing.assert_allclose(first, (0, 20, -31.7, 0, 0, 0), atol=1e-12)   # J4만 0°로
    assert len(route) == 4 and route[-1] == q_goal
    assert route[1][1] == math.radians(CFG["power"]["setback_j2_deg"])


def test_waypoints_fall_back_to_table_floor():
    # 출발 J4 +6°(J2 −35, J3 +50)에서 목표(J2 +20, J3 +41, J4 +3°)로: min(6, 3) = 3°로는 J2 +10~+20 구간이 막혀 0°까지 내린다
    q_from, q_goal = rad((0, -35, 50, 6, 0, 0)), rad((0, 20, 41, 3, 0, 0))
    assert not interlock_segment_ok(q_from, q_goal)
    assert normal_goal(q_from) and normal_goal(q_goal)
    route = interlock_waypoints(q_from, q_goal, interlock_segment_ok)
    assert math.degrees(route[0][3]) == pytest.approx(0) and route[-1] == q_goal
    assert normal_route(q_from, route)


def test_waypoints_reject_when_ends_break_rules():
    assert interlock_waypoints(rad(REST), rad((0, 20, 58.5, -10, 0, 0)), interlock_segment_ok) is None
    assert interlock_waypoints(rad((0, 20, 50, 5, 0, 0)), rad(REST), interlock_segment_ok) is None
