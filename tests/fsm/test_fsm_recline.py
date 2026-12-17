"""기대기에서 출발하는 순서(D06-5 TR-51~58): 손바닥 → 화면 2 s 후퇴 → 사람 일어남 → 제안 → 다시 손바닥 → 이동."""
import math

import pytest

from eye_level_arm.decision.fsm import Fsm  # noqa: E402
from eye_level_arm.interfaces import MovePlan, Observation, PersonState, PostureEvents  # noqa: E402


def obs(t, *, palm=False, at_recline=False, changed=False, absent=False, **kw):
    person = PersonState(True, t, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1.0), (0.2, 0, 1.0), palm, False, False, False)
    base = dict(t=t, person=person, events=PostureEvents(changed, False, absent, False),
                last_heartbeat_s=t if kw.pop("link_ok", True) else None, button=False, encoder_fault=False, gap_violation=False, gap_recovered=False,
                plan=None, aligned=False, at_recline=at_recline)
    return Observation(**{**base, **kw})


def in_state(state):
    f = Fsm()
    f.state = state
    return f


def retreating(t=10.0):
    f = in_state("S1")
    f.step(obs(t, palm=True, at_recline=True))
    return f


def test_full_sequence_needs_second_palm():
    f = in_state("S1")
    c = f.step(obs(10.0, palm=True, at_recline=True))                  # 기댄 채 손바닥
    assert (c.state, c.action) == ("S10", "retreat")
    assert f.step(obs(11.0, palm=True)).state == "S10"                 # 후퇴 중 손바닥은 무시
    assert f.step(obs(11.999)).state == "S10"                           # 후퇴 2.0 s 전
    c = f.step(obs(12.0))
    assert (c.state, c.action) == ("S1", "hold")                       # 물러난 자리 유지
    assert f.step(obs(13.0, palm=True)).state == "S1"                  # 제안 전 손바닥으로는 안 움직임
    assert f.step(obs(16.0, changed=True)).state == "S2"               # 사람 일어남 → 제안
    c = f.step(obs(17.0, palm=True))                                   # 다시 손바닥
    assert (c.state, c.action) == ("S3", "plan")


@pytest.mark.parametrize("state", ["S1", "S2"])
def test_palm_at_recline_screen_retreats_first(state):
    assert in_state(state).step(obs(1.0, palm=True, at_recline=True)).state == "S10"


def test_no_second_palm_holds_where_it_retreated():
    f = retreating()
    f.step(obs(12.2))
    f.step(obs(16.0, changed=True))
    assert f.step(obs(25.9)).state == "S2"
    c = f.step(obs(26.0))                                              # R-05 10 s
    assert (c.state, c.action) == ("S1", "hold")
    assert f.step(obs(60.0)).action == "hold"


@pytest.mark.parametrize("state", ["S1", "S2", "S10"])
@pytest.mark.parametrize("kw,after", [({"button": True}, "S9"), ({"link_ok": False}, "S6"),
                                      ({"encoder_fault": True}, "S8"), ({"gap_violation": True}, "S7")])
def test_stops_win_over_palm_and_retreat(state, kw, after):
    f = retreating() if state == "S10" else in_state(state)
    c = f.step(obs(10.5, palm=True, at_recline=True, **kw))
    assert (c.state, c.action) == (after, "hold")


def test_stop_priority_button_first():
    c = retreating().step(obs(10.5, button=True, link_ok=False, encoder_fault=True, gap_violation=True))
    assert c.state == "S9"


@pytest.mark.parametrize("state", ["S2", "S10"])
def test_absent_stops_and_returns_to_waiting(state):
    f = retreating() if state == "S10" else in_state(state)
    c = f.step(obs(10.5, absent=True, palm=True))
    assert (c.state, c.action) == ("S1", "hold")


def test_release_and_new_palm_required():
    f = in_state("S3")
    assert f.step(obs(0, button=True, palm=True)).state == "S9"
    assert f.step(obs(1, button=False)).state == "S9"
    assert f.step(obs(2, palm=True)).state == "S1"


@pytest.mark.parametrize("state", ["S1", "S2", "S3", "S10"])
def test_collision_preempts_motion(state):
    c = in_state(state).step(obs(0, collision=True, palm=True))
    assert (c.state, c.action) == ("S7", "hold")


def test_low_reserve_prevents_retreat():
    c = in_state("S1").step(obs(0, at_recline=True, palm=True, reserve_ok=False))
    assert c.action == "hold" and c.message


def test_low_reserve_prevents_recline():
    c = in_state("S2").step(obs(0, to_recline=True, palm=True, reserve_ok=False))
    assert c.action == "hold" and c.message


@pytest.mark.parametrize("angles,action", [
    ((0, -74, 35, 0, 11, 0), "move"),
    ((0, -70, 34, 0, 0, 0), "hold"),
    ((0, 75, -142.5, 0, -100, 0), "hold"),
    ((0, 0, 132, 0, -48, 0), "hold"),
    ((171, 0, 0, 0, 0, 0), "hold"),
    ((0, 0, 0, -176, 0, 0), "hold"),
    ((0, 0, 0, 0, 0, 176), "hold"),
    ((0, 0, 0, 0, 0, math.nan), "hold"),
    ((0, 0), "hold"),
])
def test_plan_must_respect_working_limits(angles, action):
    plan = MovePlan("ok", tuple(map(math.radians, angles)))
    cmd = in_state("S3").step(obs(1, plan=plan))
    assert cmd.action == action
    if action == "hold":
        assert cmd.message
