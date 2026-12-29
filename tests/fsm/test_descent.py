"""최종 장면의 하강 명령과 정지 토크 제한."""
import itertools

import numpy as np
import pytest

from eye_level_arm.control.motion import (interlock_waypoints, plan_descent, plan_move, plan_route,
                                          route_command, trapezoid_duration)
from eye_level_arm.io.sim import StopTorqueModel, static_ok
from eye_level_arm.run import CFG, REST, EYES, segment_ok
from eye_level_arm.safety.safety import normal_goal
from test_fsm_recline import in_state, obs

POSES = {k: np.radians(CFG["pose_deg"][k]) for k in ("sit", "recline", "retreat", "scene_stand")}
MODEL = StopTorqueModel()


def test_j5_limit_depends_on_j6_and_tilt():
    assert normal_goal(np.radians([0, 0, 0, 48, 55, 0]))
    assert not normal_goal(np.radians([0, 0, 0, 48, 56, 0]))
    assert not normal_goal(np.radians([0, 0, 0, 48, 55, 92]))
    assert static_ok(np.radians([0, 0, 0, 48, 56, -92]))
    assert not normal_goal(np.radians([0, 0, 0, 48, 56, -92]))  # 뒤 접기


def test_interior_overload_blocks_even_with_permissive_callback():
    a, b = np.radians([[0, -20, -80, -20, 40, 0], [0, -20, -20, -20, 40, 0]])
    assert static_ok(a) and static_ok(b) and not static_ok((a+b)/2)
    assert not segment_ok(a, b)
    assert plan_route(a, [b], lambda *_: True).result == "blocked"


@pytest.mark.parametrize("j2,raw_ok", [(0, True), (20, False)])
@pytest.mark.parametrize("external", [True, False])
def test_overload_holds_and_warns_even_on_reserve(j2, raw_ok, external):
    q = tuple(np.radians([0, j2, 0, 48, 90, 0]))
    assert static_ok(q, 1) == raw_ok and not static_ok(q)
    cmd = in_state("S1").step(obs(1, q_now=q, external_power=external))
    assert cmd.action == "hold" and "화면을 지지" in cmd.message
    assert plan_descent(q, REST, segment_ok, MODEL.ratio).result != "ok"


@pytest.mark.parametrize("key,time", [("sit", 13.19368), ("recline", 18.81576), ("retreat", 18.17576),
                                      ("scene_stand", 23.37011)])
def test_descent_limits_and_pad(key, time):
    q = POSES[key]
    plan = plan_descent(q, REST, segment_ok, MODEL.ratio)
    assert plan.result == "ok"
    cap = CFG["power"]["setback_j2_deg"]
    stage = CFG["power"]["o4_stage_deg"]
    np.testing.assert_allclose(np.degrees(plan.waypoints[0]), [0, *np.degrees(q[1:3]), 0, 0, 0])
    np.testing.assert_allclose(np.degrees(plan.waypoints[1]), [0, min(np.degrees(q[1]), cap), stage, 0, 0, 0])
    dur = plan.durations_s
    assert sum(dur) == pytest.approx(time, abs=.00001)
    assert dur[-2:] == pytest.approx((1.7, 1))
    path = np.array([route_command(q, (*plan.waypoints, plan.q_goal), dur, t, descent=True)
                     for t in np.arange(0, sum(dur), .01)])
    v = np.degrees(np.diff(path, axis=0))/.01
    assert np.all(abs(v) <= np.minimum(10, CFG["joint"]["cmd_speed_deg_s"]) + 1e-7)
    assert np.all(abs(np.diff(v, axis=0))/.01 <= np.minimum(20, CFG["joint"]["cmd_accel_deg_s2"]) + 1e-7)
    np.testing.assert_allclose(path[-1], REST)


def test_all_transition_starts_keep_torque_and_time_limits():
    for a, b in itertools.permutations([*POSES.values(), REST], 2):
        pts = interlock_waypoints(a, b, segment_ok)
        times = [trapezoid_duration(x, y) for x, y in zip([a, *pts], pts)]
        for j in range(1, 6):
            start = route_command(a, pts, times, sum(times)*j/6)
            plan = plan_descent(start, REST, segment_ok, MODEL.ratio)
            assert plan.result == "ok" and sum(plan.durations_s) <= 30


def test_move_prioritizes_face_then_reports_fallback_and_unreachable():
    best = plan_move(REST, *EYES["stand"], segment_ok)
    assert best.result == "ok" and best.reason is None
    np.testing.assert_allclose(best.q_goal, POSES["scene_stand"])
    other = plan_move(REST, *EYES["stand"], segment_ok, distances=(.60, .54))
    assert other.result == "ok" and other.drop_mm == 50 and other.reason is None
    bad = plan_move(REST, (0, -4, 5), (0, 1, 0), segment_ok)
    assert bad.result == "no_solution" and bad.q_goal is None


def test_stop_button_keeps_deadline_during_overload():
    f = in_state("S1")
    q = tuple(np.radians([0, 20, 0, 48, 90, 0]))
    for t in (1, 1.1):
        cmd = f.step(obs(t, q_now=q, button=True, stopped=False))
        assert (cmd.state, cmd.action, cmd.stop_by_s) == ("S9", "hold", 2)
        assert "화면을 지지" in cmd.message and cmd.warning_sound


def test_descent_block_reasons():
    assert plan_descent(REST, REST, segment_ok, MODEL.ratio).reason == "이미 안착"
    assert plan_descent(POSES["sit"], REST, lambda *_: False, MODEL.ratio).reason == "하강 경로 거부"


def test_normal_target_with_slow_wrist_descent_is_not_approved():
    from test_review3_counterexamples import ready, frame
    start = POSES["scene_stand"]
    goal = tuple(np.radians([0, -3, -52, 48, 0, 92]))
    plan = plan_route(start, [goal], segment_ok, MODEL.ratio)
    assert plan.result == "ok" and normal_goal(goal)
    cmd = ready().step(frame(0, q_now=tuple(start), plan=plan))
    assert (cmd.state, cmd.action, cmd.message) == ("S7", "hold", "하강 시간 초과")
