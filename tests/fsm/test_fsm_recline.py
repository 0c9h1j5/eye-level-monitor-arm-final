"""기대기에서 출발하는 순서(D06-5 TR-51~58): 손바닥 → 화면 2 s 후퇴 → 사람 일어남 → 제안 → 다시 손바닥 → 이동."""
import math

import pytest

from eye_level_arm.decision.fsm import Fsm  # noqa: E402
from eye_level_arm.interfaces import MovePlan, Observation, PersonState, PostureEvents, SelfCheck  # noqa: E402


def obs(t, *, palm=False, at_recline=False, changed=False, absent=False, **kw):
    person = PersonState(True, t, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1.0), (0.2, 0, 1.0), palm, False, False)
    base = dict(t=t, person=person, events=PostureEvents(changed, False, absent, False),
                last_heartbeat_s=t if kw.pop("link_ok", True) else None, button=False, encoder_fault=False, gap_violation=False, gap_recovered=False,
                plan=None, aligned=False, at_recline=at_recline, q_now=(0.0,) * 6)
    return Observation(**{**base, **kw})


def in_state(state):
    f = Fsm()
    f.step(obs(-3, checks=SelfCheck(True, True, True)))
    f.step(obs(-2, registered=True))
    f.step(obs(-1, absent=True))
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
    assert f.step(obs(1, button=False, stopped=True)).state == "S9"   # 정지 확인은 승인보다 앞선 관측에서
    assert f.step(obs(2, palm=True, stopped=True)).state == "S1"   # 정지 기한(1 s)을 지났으므로 실제 정지 확인이 있어야 한다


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


@pytest.mark.parametrize("started", [False, True])
def test_low_reserve_stops_approved_recline(started):
    # R-23: 부족하면 경고하고 기대기·후퇴를 금지한다.
    f = in_state("S2")
    assert f.step(obs(0, palm=True, to_recline=True)).action == "plan"
    plan = MovePlan("ok", (0.0,) * 6, q_from=(0.0,) * 6)
    if started:
        assert f.step(obs(0.1, plan=plan)).action == "move"
    c = f.step(obs(0.2, plan=plan, reserve_ok=False))
    assert (c.state, c.action) == ("S1", "hold")
    assert c.message and c.warning_sound
    assert f.step(obs(0.3, plan=plan, reserve_ok=True)).action == "hold"


def test_low_reserve_stops_retreat_in_progress():
    # R-23: 부족하면 경고하고 기대기·후퇴를 금지한다.
    f = retreating()
    c = f.step(obs(10.5, reserve_ok=False))
    assert (c.state, c.action) == ("S1", "hold")
    assert c.message and c.warning_sound
    assert f.step(obs(11, reserve_ok=True)).action == "hold"


@pytest.mark.parametrize("action", ["move", "retreat"])
def test_low_reserve_warns_when_user_leaves_during_recline_or_retreat(action):
    # R-23: 기동 시와 하루 한 번 점검해 부족하면 경고하고 기대기·후퇴를 금지한다.
    if action == "move":
        f = in_state("S2")
        assert f.step(obs(0, palm=True, to_recline=True)).action == "plan"
        plan = MovePlan("ok", (0.0,) * 6, q_from=(0.0,) * 6)
        moving = f.step(obs(0.1, plan=plan))
    else:
        f = in_state("S1")
        moving = f.step(obs(0.1, palm=True, at_recline=True))
    assert moving.action == action
    c = f.step(obs(0.2, absent=True, reserve_ok=False))
    assert (c.state, c.action) == ("S1", "hold")
    assert c.message == "예비 전원 용량을 확인하세요" and c.warning_sound


@pytest.mark.parametrize("phase", ["approval", "before_move", "during_move"])
def test_low_reserve_blocks_every_move(phase):
    # R-23: 용량이 부족하면 맞춤 이동도 승인·실행 직전·진행 중에 멈추고 경고한다.
    f = in_state("S2")
    plan = MovePlan("ok", (0.0,) * 6, q_from=(0.0,) * 6)
    if phase == "approval":
        c = f.step(obs(0, palm=True, reserve_ok=False))
    else:
        assert f.step(obs(0, palm=True)).action == "plan"
        if phase == "during_move":
            assert f.step(obs(0.1, plan=plan)).action == "move"
        c = f.step(obs(0.2, plan=plan, reserve_ok=False))
    assert (c.state, c.action) == ("S1", "hold")
    assert c.message == "예비 전원 용량을 확인하세요" and c.warning_sound


def test_button_release_and_palm_in_same_step_is_rejected():
    # R-12: 버튼을 풀고 그 뒤에 새 손바닥이 있어야 다시 움직인다.
    f = in_state("S1")
    assert f.step(obs(0, button=True)).state == "S9"
    assert f.step(obs(1, palm=True, stopped=True)).state == "S9"      # 해제와 같은 관측
    assert f.step(obs(2, palm=True, stopped=True)).state == "S1"      # 그 뒤 새 손바닥(정지 기한을 지나 정지 확인 필요)


def test_blocked_plan_needs_removal_then_later_palm():
    # R-08: 경로가 막히면 멈춰 경고하고, 제거 확인 다음 관측부터 새 승인을 받는다.
    f = in_state("S3")
    c = f.step(obs(0, plan=MovePlan("blocked", None)))
    assert c.state == "S7" and c.warning_sound                                        # 막힘은 경고음까지
    assert f.step(obs(1, palm=True, stopped=True)).state == "S7"                       # 제거 확인 전
    assert f.step(obs(2, gap_recovered=True, palm=True, stopped=True)).state == "S7"   # 제거 확인과 같은 관측
    assert f.step(obs(3, palm=True, stopped=True)).state == "S1"                       # 그 뒤 새 손바닥


@pytest.mark.parametrize("result", ["no_solution", "torque"])
def test_unreachable_plan_warns_without_sound_and_next_palm_returns(result):
    # 해 없음·토크 초과는 막힘이 아니므로 제거 확인 없이 다음 새 손바닥으로 대기로 돌아간다.
    f = in_state("S3")
    c = f.step(obs(0, plan=MovePlan(result, None)))
    assert c.state == "S7" and c.message and not c.warning_sound
    assert f.step(obs(0.5, stopped=True)).state == "S7"   # S7에 들면 실제 정지 확인을 먼저 받는다
    assert f.step(obs(1, palm=True, stopped=True)).state == "S1"


def test_final_range_boundary_in_radian_plan():
    # D06-3: J3 운전 상한 +56.6°(기구 +58.5°, 허용 오차 1e-6°), J5 ±93°. 라디안 계획 입력에서 경계는 받고 바로 밖은 거부한다.
    j3, j5 = math.radians(56.6), math.radians(93)
    for angle, wrist, action in (
        (j3, 0, "move"),
        (j3 + math.radians(2e-6), 0, "hold"),
        (math.radians(58.5), 0, "hold"),
        (0, j5, "move"),                              # J3 0° 이하에서는 J5 전 범위
        (0, math.nextafter(j5, math.inf), "hold"),
        (0, -j5, "move"),
        (j3, j5, "hold"),                             # 여섯 축 규칙: J3 > 0°에서 J5를 돌리면 화면이 기둥·긴 팔과 닿는다(메시 반례)
    ):
        plan = MovePlan("ok", (0, math.radians(10) if wrist else 0, angle, 0, wrist, 0), q_from=(0.0,) * 6)
        assert in_state("S3").step(obs(1, plan=plan)).action == action


@pytest.mark.parametrize("angles,action", [
    ((0, -35, 0, 0, 0, 0), "hold"),
    ((0, -35, 0, 35, 0, 0), "move"),
    ((0, -36, 0, 0, 0, 0), "hold"),
    ((0, 21, 0, 0, 0, 0), "hold"),
    ((0, 0, 68.5, 0, 0, 0), "hold"),
    ((0, 0, -164.2, 0, 0, 0), "hold"),   # 기구 하한이지만 운전 하한 −85° 밖(2026-12-22 확정)
    ((0, 0, -85, 0, 0, 0), "hold"),
    ((0, 10, -85, 35, 0, 0), "move"),
    ((0, 0, -85.01, 0, 0, 0), "hold"),
    ((0, 0, 0, -43, 0, 0), "move"),
    ((0, 0, 0, -44, 0, 0), "hold"),
    ((0, 0, 0, 48, 0, 0), "move"),
    ((0, 0, 0, 53, 0, 0), "hold"),
    ((171, 0, 0, 0, 0, 0), "hold"),
    ((0, 0, 0, 0, 0, 93), "hold"),
    ((0, 0, 0, 0, 0, math.nan), "hold"),
    ((0, 0), "hold"),
])
def test_plan_must_respect_working_limits(angles, action):
    plan = MovePlan("ok", tuple(map(math.radians, angles)), q_from=(0.0,) * 6)
    cmd = in_state("S3").step(obs(1, plan=plan))
    assert cmd.action == action
    if action == "hold":
        assert cmd.message
