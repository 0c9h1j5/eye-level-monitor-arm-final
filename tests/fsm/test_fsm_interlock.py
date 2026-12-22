"""S3 이동 계획의 J3 운전 상한과 큰 접힘 연동(D06-3, D06-5, D08 H-04)."""
import math

import pytest

from eye_level_arm.control.motion import interlock_waypoints
from eye_level_arm.interfaces import MovePlan
from eye_level_arm.safety.safety import interlock_segment_ok

from test_fsm_recline import in_state, obs

REST = (0, 20, 56.6, 0, 0, 0)
RECLINE = (0, 20, -31.7, 36, 0, 0)


def rad(q_deg):
    return tuple(math.radians(v) for v in q_deg)


def step(plan):
    return in_state("S3").step(obs(1, plan=plan, q_now=plan.q_from))


@pytest.mark.parametrize("goal,action", [
    (REST, "move"),
    ((0, 20, 56.6, 0.5, 0, 0), "hold"),       # 받침 쪽 연동 경계 밖
    ((0, 20, 58.5, -10, 0, 0), "hold"),       # 기구 범위 안이지만 운전 상한 밖
    ((0, 20, 45, 48, 90, 0), "hold"),         # J4 +48°는 J3 +41.1° 이하에서만
    ((0, 20, 41.1, 48, 0, 0), "move"),
])
def test_goal_must_keep_interlock(goal, action):
    cmd = step(MovePlan("ok", rad(goal), q_from=(0.0,) * 6))
    assert cmd.action == action
    if action == "hold":
        assert cmd.state == "S7" and cmd.message


def test_waypoint_breaking_interlock_is_rejected():
    plan = MovePlan("ok", rad(REST), q_from=(0.0,) * 6, waypoints=(rad((0, 20, 50, 5, 0, 0)),))
    assert step(plan).action == "hold"


def test_straight_path_through_pad_side_is_rejected():
    # 기대기 → 쉬기 직선은 J3가 +41.1°를 지날 때 J4가 +6.3°다
    plan = MovePlan("ok", rad(REST), q_from=rad(RECLINE))
    assert step(plan).action == "hold"


def test_j4_first_route_is_accepted():
    q_from, q_goal = rad(RECLINE), rad(REST)
    route = interlock_waypoints(q_from, q_goal, interlock_segment_ok)
    plan = MovePlan("ok", q_goal, q_from=q_from, waypoints=route[:-1])
    assert step(plan).action == "move"


def test_unsafe_start_is_rejected():
    plan = MovePlan("ok", rad(REST), q_from=rad((0, 20, 58.5, -10, 0, 0)))
    assert step(plan).action == "hold"
