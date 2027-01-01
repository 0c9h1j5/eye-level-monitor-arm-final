"""Route-only obstacles from a separate, more recent MuJoCo depth view."""

import numpy as np
import pytest

from eye_level_arm.review.depth import Map, estimate, render
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.review.vision import Features, Hand
from eye_level_arm.run import CFG, DT

DESK = Map(0.0055, [])
DEPTH = np.full((360, 640), 0.87)
UV = np.array(
    [[312, 110], [327, 110], [312, 110], [327, 110], [275, 163], [364, 163], [320, 122]]
)
PALM = Hand("Open_Palm", 0.95, 4)


def obstacle(retreat):
    y = -0.05 if retreat else -0.28
    return estimate(render([("box", [0.16, y, 0.26], [0.015, 0.015, 0.255])]))


def replay(retreat, alerts, approve_again=False):
    q = np.radians(CFG["pose_deg"]["recline" if retreat else "sit"])
    arm = Replay(q=q)
    if retreat:
        # Initial condition: an already arrived recline, real FSM and real Executor.
        arm.recline_goal = q.copy()
    angles, centers = [], []
    for k in range(1501 if approve_again else 901):
        t = k * DT
        frame = None
        if k % 50 == 0:
            hands = [] if k < 200 else [PALM]
            if approve_again and 650 <= k < 850:
                hands = [Hand("Victory", 0.95, 2)]
            stamp = round(t - 0.04, 6)
            frame = Frame(stamp, Features(hands, UV), DEPTH, DESK, stamp, stamp)
        arm.tick(t, frame, depth_alert=alerts.get(k))
        angles.append(arm.sim.q)
        centers.append(arm.sim.screen()[0])
    return arm, np.array(angles), np.array(centers)


@pytest.mark.parametrize("retreat", [False, True])
@pytest.mark.parametrize("arrival", [349, 350])
def test_alert_before_or_with_plan(retreat, arrival):
    world = obstacle(retreat)
    arm, q, c = replay(retreat, {arrival: (0.68, world)})
    assert world.clear(q[0], [])
    print(
        retreat,
        arrival,
        world.clearance(q[0]),
        arm.events,
        np.ptp(np.degrees(q), axis=0).max(),
        np.ptp(c, axis=0).max() * 1000,
    )
    assert np.ptp(np.degrees(q), axis=0).max() < 1e-6, arm.events
    assert np.ptp(c, axis=0).max() < 1e-9
    assert not any(e[2] in ("move", "retreat") for e in arm.events)


@pytest.mark.parametrize("stamp,arrival", [(0.66, 349), (0.66, 350)])
def test_equal_main_timestamp_cannot_clear(stamp, arrival):
    arm, q, c = replay(False, {arrival: (stamp, obstacle(False))})
    assert np.ptp(q, axis=0).max() < 1e-8 and np.ptp(c, axis=0).max() < 1e-9
    assert arm.fsm.state == "S9"


@pytest.mark.parametrize("fault", ["empty", "stale", "reversed", "duplicate", "future"])
def test_bad_alert_cannot_rearm(fault):
    alert = {
        "empty": (0.69, None),
        "stale": (0.49, DESK),
        "reversed": (0.67, DESK),
        "duplicate": (0.68, DESK),
        "future": (0.71, DESK),
    }[fault]
    arm, q, c = replay(False, {349: (0.68, obstacle(False)), 350: alert})
    assert arm.fsm.state == "S9" and not arm.started
    assert np.ptp(q, axis=0).max() < 1e-8 and np.ptp(c, axis=0).max() < 1e-9


@pytest.mark.parametrize("retreat", [False, True])
def test_newer_main_before_approval_replaces_alert(retreat):
    # No route has been vetoed yet. Main map at .66 is newer than alert at .65.
    arm, q, c = replay(retreat, {349: (0.65, obstacle(retreat))})
    assert arm.alert_map is None
    assert np.ptp(np.degrees(q), axis=0).max() > 1
    assert np.ptp(c, axis=0).max() > 0.01


def test_explicit_reapproval_after_veto():
    arm, q, c = replay(False, {349: (0.68, obstacle(False))}, True)
    starts = [e[0] for e in arm.events if e[2] == "move"]
    print(
        "reapproval",
        arm.events,
        np.ptp(np.degrees(q), axis=0).max(),
        np.ptp(c, axis=0).max() * 1000,
    )
    assert not starts and arm.fsm.state == "S1"
    assert arm.events[-1][:3] == [2.0, "S1", "hold"]
    assert np.ptp(q, axis=0).max() < 1e-8
    assert np.ptp(c, axis=0).max() < 1e-9


@pytest.mark.parametrize("case", ["clear", "blocked", "stale"])
def test_retry_retreat_after_clear_and_second_palm(case):
    print("retry", case)
    q0 = np.radians(CFG["pose_deg"]["recline"])
    arm = Replay(q=q0)
    arm.recline_goal = q0.copy()
    world = obstacle(True)
    q, c, speed = [], [], []
    for k in range(3001):
        t = k * DT
        frame = None
        if k % 50 == 0:
            hands = [] if k < 200 else [PALM]
            if (
                650 <= k < 850
                or 1200 <= k < 1400
                or (case != "clear" and (1800 <= k < 2000 or 2350 <= k < 2550))
            ):
                hands = [Hand("Victory", 0.95, 2)]
            stamp = round(t - 0.04, 6)
            desk = world if case != "clear" and 400 <= k <= 1550 else DESK
            map_t = stamp
            if case == "stale" and k == 1550:
                # A delayed clear map must not override the remaining obstacle.
                desk, map_t = DESK, 2.90
            frame = Frame(stamp, Features(hands, UV), DEPTH, desk, stamp, map_t)
        # tick applies the command at t, then advances MuJoCo to t + DT.
        assert abs(arm.sim.data.time - t) < 1e-9
        q.append(np.degrees(arm.sim.q))
        c.append(arm.sim.screen()[0].copy() * 1000)
        speed.append(np.max(abs(np.degrees(arm.sim.qd))))
        arm.tick(t, frame, depth_alert=(0.68, world) if k == 349 else None)
        if k in (350, 351, 400, 1000, 1549):
            assert arm.recline_goal is not None
            assert (arm.alert_map is not None) == (k < 400)
        start = 1550 if case == "clear" else 2700
        if 1550 <= k < start:
            assert arm.recline_goal is not None and not arm.started
        if k == start:
            assert arm.recline_goal is None and arm.started
        if k in (350, 351, 400, 1000, 1549, 1550, 1800, 2050, 2300, 2550, 2600, 3000):
            print(
                round(t, 6),
                arm.fsm.state,
                arm.recline_goal is not None,
                arm.alert_map is not None,
                q[-1].round(7).tolist(),
                c[-1].round(7).tolist(),
                speed[-1],
            )
    print(arm.events)
    assert arm.events[2][:4] == [0.7, "S10", "hold", "retreat"]
    assert arm.events[3][:3] == [0.702, "S9", "hold"]
    assert arm.events[4][:3] == [2.0, "S1", "hold"]
    assert (
        np.ptp(q[:1550], axis=0).max() < 1e-6 and np.ptp(c[:1550], axis=0).max() < 1e-6
    )
    if case != "clear":
        if case == "blocked":
            assert arm.events[5][:4] == [3.1, "S10", "hold", "retreat"]
            assert arm.events[6][:3] == [3.102, "S9", "hold"]
        else:
            assert arm.events[5][:4] == [3.1, "S9", "hold", "clock"]
        assert arm.events[-2][:3] == [4.3, "S1", "hold"]
        assert arm.events[-1][:3] == [5.4, "S10", "retreat"]
        assert np.ptp(q[: start + 1], axis=0).max() < 1e-6
        assert np.ptp(c[: start + 1], axis=0).max() < 1e-6
        assert q[-1][1] < q[start][1] - 0.5 and c[-1][1] > c[start][1] + 5
        return
    assert arm.events[5][:3] == [3.1, "S10", "retreat"]
    assert arm.events[6][:3] == [5.1, "S1", "hold"]
    assert len(arm.events) == 7 and arm.recline_goal is None
    assert (
        np.ptp(q[1550:2551], axis=0).max() > 1
        and np.ptp(c[1550:2551], axis=0).max() > 10
    )

    assert c[2550][1] - c[1550][1] > 60 and q[1550][1] - q[2550][1] > 8
    threshold = CFG["motion"]["stopped_deg_s"]
    assert speed[2550] > threshold and speed[-1] < threshold
    stopped = next(k for k in range(2550, len(q)) if speed[k] < threshold)
    print(
        "stopped",
        stopped * DT,
        q[stopped][1],
        "J2 change through 6s",
        q[-1][1] - q[stopped][1],
    )

    assert speed[stopped - 1] >= threshold > speed[stopped]
    for k in range(2550, 2651):
        print("feedback", round(k * DT, 6), speed[k], q[k][1], c[k][1])


@pytest.mark.parametrize("interrupt", [None, "button", "depth"])
def test_retreat_endpoint_only_on_normal_completion(interrupt):
    q = np.radians(CFG["pose_deg"]["recline"])
    arm = Replay(q=q)
    arm.recline_goal = q.copy()
    for k in range(1351):
        t = k * DT
        frame = None
        if k % 50 == 0:
            stamp = round(t - 0.04, 6)
            hands = [] if k < 200 else [PALM]
            frame = Frame(stamp, Features(hands, UV), DEPTH, DESK, stamp, stamp)
        last = k == 1350
        arm.tick(
            t,
            frame,
            button=last and interrupt == "button",
            depth_alert=(2.68, None) if last and interrupt == "depth" else None,
        )
        if k == 350:
            goal = np.array(arm.plan.q_goal)
            assert arm.fsm.state == "S10"
    if interrupt:
        assert arm.fsm.state == "S9"
        assert np.max(abs(arm.executor.q_cmd - goal)) > 1e-9
    else:
        assert arm.fsm.state == "S1"
        np.testing.assert_array_equal(arm.executor.q_cmd, goal)
        assert not arm.executor.busy(2.7)
