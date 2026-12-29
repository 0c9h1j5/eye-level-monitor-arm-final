"""자세 기준각(영상 기준, 2026-12-22)과 쉬는 자세에서 바로 가면 연동을 어기는 세 길(D06-3, D06-5, D07, D08 H-04).

눈 위치는 모델 좌표(mm, J1 축 기준 앞뒤 Y, 바닥 위 높이). 책상 0.72 m, 모델 바닥 Z = −714.5 mm다.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from eye_level_arm.config import load_config
from eye_level_arm.control.motion import (interlock_waypoints, route_duration, trapezoid_duration,
                                          trapezoid_progress)
from eye_level_arm.safety.safety import interlock_segment_ok, normal_goal, normal_route

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts" / "final"))
import kin  # noqa: E402

CFG = load_config()
REST = tuple(CFG["rest"][f"j{k}_deg"] for k in range(1, 7))
POSE = CFG["pose_deg"] | {"rest": REST}
FLOOR_Z = -714.5
VIDEO_EYE = {"sit": (-760.92, 1198.65), "recline": (-1046.41, 902.11), "stand": (-807.89, 1560.03)}
SCENE_EYE = {"sit": (-760.92, 1198.65), "recline": (-1025.98, 900.0), "stand": (-665.98, 1560.0)}
GAZE_DEG = {"sit": 0.0, "recline": 32.0, "stand": 0.0}


def rad(q_deg):
    return tuple(math.radians(v) for v in q_deg)


def error_and_distance(name, q_deg, eye):
    p, _, _ = kin.screen_state(q_deg)
    dy, dz = p[1] - eye[0], p[2] - (eye[1] + FLOOR_Z)
    g = math.radians(GAZE_DEG[name])
    return dz * math.cos(g) - dy * math.sin(g), math.hypot(dy, dz)


def ok(name, q_deg, eye):
    e, d = error_and_distance(name, q_deg, eye)
    if name=="stand" and eye==VIDEO_EYE["stand"]:
        e += 50
    return abs(e) <= 30 and 500 <= d <= 700


@pytest.mark.parametrize("name", ["sit", "recline", "retreat", "stand", "scene_stand"])
def test_reference_poses_keep_ranges_and_interlock(name):
    assert normal_goal(rad(POSE[name]))


@pytest.mark.parametrize("name,err,dist", [("sit", 8.42, 588.96), ("recline", -0.12, 650.72), ("stand", -17.81, 636.79)])
def test_video_poses_meet_previous_criteria_at_video_eyes(name, err, dist):
    e, d = error_and_distance(name, POSE[name], VIDEO_EYE[name])
    assert (e, d) == (pytest.approx(err, abs=0.01), pytest.approx(dist, abs=0.01))
    assert abs(e) <= 30 and 500 <= d <= 700  # 이전 영상 높이 기준


def test_previous_scene_stand_needs_its_own_angles():
    # 장면 서기 눈은 영상보다 142 mm 화면 쪽이라 영상 각이면 495 mm로 하한 500 mm에 못 미친다
    _, d = error_and_distance("stand", POSE["stand"], SCENE_EYE["stand"])
    assert d == pytest.approx(494.95, abs=0.01) and d < 500
    # 장면용 각은 역기구학으로 다시 풀었다(눈–화면 0.60 m). 이전 −17/−41/48은 502 mm에 진입 6.40 s였다
    e, d = error_and_distance("stand", [0, -26.5, -40.8, 48, 0, 0], SCENE_EYE["stand"])
    assert d == pytest.approx(600.36, abs=0.05) and abs(e) < 1


@pytest.mark.parametrize("goal,eye,entry", [
    ([0, -26.5, -40.8, 48, 0, 0], SCENE_EYE["stand"], 4.500),
    (POSE["scene_stand"], VIDEO_EYE["stand"], 4.495),
])
def test_sit_to_scene_stand_enters_within_r03(goal, eye, entry):
    qa, qb = np.radians(POSE["sit"]), np.radians(goal)
    first = None
    for t in np.arange(0, trapezoid_duration(qa, qb) + 1e-9, 0.005):
        if ok("stand", np.degrees(qa + (qb - qa) * trapezoid_progress(qa, qb, t)), eye):
            first = t if first is None else first
        else:
            first = None
    assert first == pytest.approx(entry, abs=0.003) and first + 0.1 + 0.5 <= 6.0


@pytest.mark.parametrize("name", ["sit", "recline"])
def test_video_sit_and_recline_also_fit_scene_eyes(name):
    assert ok(name, POSE[name], SCENE_EYE[name])


@pytest.mark.parametrize("goal,total", [("recline", 12.5175), ("retreat", 12.5048), ("stand", 13.77875), ("scene_stand", 13.80375)])
def test_rest_to_far_poses_lowers_j4_first(goal, total):
    q_from, q_goal = rad(REST), rad(POSE[goal])
    assert not interlock_segment_ok(q_from, q_goal)          # 바로 가면 J3 +41.1° 위에서 J4 상한을 넘는다
    route = interlock_waypoints(q_from, q_goal, interlock_segment_ok)
    assert route is not None and route[-1] == q_goal and normal_route(q_from, route)
    stage = CFG["power"]["o4_stage_deg"]
    cap = CFG["power"]["setback_j2_deg"]
    assert len(route) == 4
    np.testing.assert_allclose(np.degrees(route[:2]), [[0, 20, stage, 0, 0, 0], [0, cap, stage, 0, 0, 0]])
    expected = POSE[goal][:3] + [0] + POSE[goal][4:]
    if goal == "stand":
        expected[1] = cap
    np.testing.assert_allclose(np.degrees(route[-2]), expected, atol=1e-12)
    assert route_duration(q_from, route) == pytest.approx(total, abs=0.005)
    # 거꾸로(→ 쉬기)도 J4를 먼저 내리고 시간은 같다
    back = interlock_waypoints(q_goal, q_from, interlock_segment_ok)
    assert normal_route(q_goal, back)
    assert (q_goal, *back) == (q_from, *route)[::-1]
    assert route_duration(q_goal, back) == pytest.approx(total, abs=0.005)


@pytest.mark.parametrize("a,b,total,enter", [("sit", "recline", 5.28125, 3.790), ("sit", "stand", 6.00, 5.040)])
def test_trapezoid_enters_previous_criteria_before_six_seconds(a, b, total, enter):
    qa, qb = np.radians(POSE[a]), np.radians(POSE[b])
    T = trapezoid_duration(qa, qb)
    assert T == pytest.approx(total, abs=0.005)
    first = None
    for t in np.arange(0, T + 1e-9, 0.005):
        q = np.degrees(qa + (qb - qa) * trapezoid_progress(qa, qb, t))
        error, distance = error_and_distance(b, q, VIDEO_EYE[b])
        if abs(error)<=30 and 500<=distance<=700:
            first = t if first is None else first
        else:
            first = None
    assert first == pytest.approx(enter, abs=0.003)
    assert first + 0.1 + (0.5 if b == "stand" else 0) <= 6.0


def test_retreat_moves_screen_67_74_mm_back_in_2_s():
    # 후퇴: 기대기에서 화면 가운데를 Y로 67.74 mm 물린다(최종 각 11.2/−11.7/42.9), 사다리꼴 2.0 s
    a, _, _ = kin.screen_state(POSE["recline"])
    b, _, _ = kin.screen_state(POSE["retreat"])
    assert b[1] - a[1] == pytest.approx(67.74, abs=0.01)
    assert (b[1], b[2]) == (pytest.approx(-426.76, abs=0.01), pytest.approx(507.69, abs=0.01))
    assert trapezoid_duration(rad(POSE["recline"]), rad(POSE["retreat"])) == pytest.approx(2.0, abs=1e-6)


def test_descent_route_aligns_wrist_first_and_keeps_six_axis_rule():
    # 재검수 반례: (0,0,−5,0,60,0)°에서 쉬는 자세로 곧장 가면 중간에 J3 > 0°·J5 ≠ 0°다. 하강도 이동과 같은 함수로 계획한다
    from eye_level_arm.control.motion import plan_route, return_points
    from eye_level_arm.safety.safety import six_axis_segment_ok

    def seg(a, b):
        return interlock_segment_ok(a, b) and six_axis_segment_ok(a, b)
    start = rad((0, 0, -5, 0, 60, 0))
    pts = return_points(start, rad(REST), seg)
    assert pts[0][4] == 0 and pts[0][5] == 0 and pts[0][2] == start[2]          # 손목 먼저
    plan = plan_route(start, pts, seg)
    assert plan.result == "ok" and all(d > 0 for d in plan.durations_s)
    assert not six_axis_segment_ok(start, rad(REST))                             # 곧장 가면 규칙 위반

def test_fold_condition_is_geometric_and_preserves_sit():
    start = rad(REST)
    sit = rad(POSE["sit"])
    assert interlock_waypoints(start, sit, interlock_segment_ok) == (sit,)
    assert interlock_waypoints(sit, start, interlock_segment_ok) == (start,)
    other = rad((0, -8, -30, 20, 0, 0))
    route = interlock_waypoints(start, other, interlock_segment_ok)
    assert route[1][1] == math.radians(CFG["power"]["setback_j2_deg"])
    assert interlock_waypoints(start, other, lambda a, b: b != route[1]) is None


@pytest.mark.parametrize("target,eye,entry", [
    ("recline", VIDEO_EYE["recline"], 10.615),
    ("recline", SCENE_EYE["recline"], 11.075),
    ("stand", VIDEO_EYE["stand"], 10.69),
    ("scene_stand", VIDEO_EYE["stand"], 11.830),
])
def test_rest_entry_times_with_previous_video_criterion(target, eye, entry):
    from eye_level_arm.control.motion import route_command
    from eye_level_arm.run import segment_ok
    x = rad(REST)
    pts = interlock_waypoints(x, rad(POSE[target]), segment_ok)
    times = [trapezoid_duration(u, v) for u, v in zip([x, *pts], pts)]
    key = "stand" if target == "scene_stand" else target
    first = None
    for t in np.arange(0, sum(times), .005):
        q = np.degrees(route_command(x, pts, times, t))
        e, d = error_and_distance(key, q, eye)
        aligned = (abs(e) <= 30 and 500 <= d <= 700) if target == "stand" else ok(key, q, eye)
        if aligned:
            if first is None:
                first = t
        else:
            first = None
    assert first == pytest.approx(entry) and sum(times) - first >= 1


def test_reference_planner_and_r03_both_directions():
    from eye_level_arm.control.motion import plan_move, route_command
    from eye_level_arm.run import EYES, StopTorqueModel, segment_ok
    model = StopTorqueModel()
    start = rad(REST)
    for key, expected in [("recline", None), ("sit", None), ("stand", 5.095), ("sit", 5.080)]:
        plan = plan_move(start, *EYES[key], segment_ok, model.ratio)
        assert plan.result == "ok"
        np.testing.assert_allclose(plan.q_goal, rad(POSE["scene_stand" if key == "stand" else key]))
        if expected is not None:
            first = None
            for t in np.arange(0, sum(plan.durations_s) + 1.01, .005):
                q = route_command(start, (*plan.waypoints, plan.q_goal), plan.durations_s, t)
                if ok(key, np.degrees(q), VIDEO_EYE[key]):
                    if first is None:
                        first = t
                else:
                    first = None
            total = first + .1 + (.5 if key == "stand" else 0)
            assert total == pytest.approx(expected) and total <= 6
        start = plan.q_goal


def test_reference_height_margin_falls_back_to_ik():
    from eye_level_arm.control.motion import plan_move
    from eye_level_arm.run import EYES, segment_ok
    eye, gaze = EYES["sit"]
    for dz, use_reference in [(-.011, True), (-.012, False)]:
        plan = plan_move(rad(REST), (eye[0], eye[1], eye[2]+dz), gaze, segment_ok)
        assert plan.result == "ok"
        assert np.allclose(plan.q_goal, rad(POSE["sit"])) == use_reference


def test_recline_endpoint_is_exact_at_j2_upper_limit():
    from eye_level_arm.control.motion import route_command
    start, end = rad(POSE["sit"]), rad(POSE["recline"])
    duration = trapezoid_duration(start, end)
    actual = route_command(start, [end], [duration], duration)
    np.testing.assert_array_equal(actual, end)
    assert normal_goal(actual)


def test_video_stand_misses_current_baseline():
    error, _ = error_and_distance("stand", POSE["stand"], VIDEO_EYE["stand"])
    assert error + 50 == pytest.approx(32.19, abs=.01)
    assert error + 50 > 30
