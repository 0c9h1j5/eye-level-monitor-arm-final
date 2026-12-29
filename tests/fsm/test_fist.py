"""R-26·T-34. 카메라 대신 새 주먹과 새 손바닥을 한 관측씩 넣는다."""
import pytest

from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import SelfCheck

from test_follow import OK, following
from test_fsm_recline import in_state, obs, retreating


def signal(t, *, fist=False, confirm=False, stopped=True, **kw):
    sample = obs(t, stopped=stopped, **kw)
    sample.person.fist_new = fist
    sample.person.confirm = confirm
    return sample


def fixed():
    f = following()
    assert f.step(signal(7, fist=True)).state == "S9"
    assert f.step(signal(7.1)).action == "hold"
    return f


def moving():
    f = in_state("S2")
    assert f.step(signal(1, palm=True)).action == "plan"
    assert f.step(signal(2, plan=OK)).action == "move"
    return f


def test_move_stops_with_deadline_and_quiet_notice():
    f = moving()
    c = f.step(signal(3, fist=True, stopped=False, plan=OK))
    assert (c.state, c.action, c.stop_by_s) == ("S9", "hold", 4)
    assert "고정" in c.message and not c.warning_sound
    assert not f._follow and f._approved is None
    assert f.step(signal(3.1, stopped=False)).message is None
    late = f.step(signal(4.1, stopped=False, palm=True))
    assert late.warning_sound and late.stop_by_s == 4 and late.action == "hold"
    assert f.step(signal(4.2, palm=True)).action == "hold"


def test_standing_and_reclining_do_not_prompt_or_move():
    f = fixed()
    for t, toward in [(11, False), (15, True)]:
        c = f.step(signal(t, changed=True, move_toward_person=toward, posture_held_s=3))
        assert (c.action, c.message) == ("hold", None)


@pytest.mark.parametrize("reclined", [True, False])
def test_palm_matches_measured_pose_before_retreat_and_follows(reclined):
    f = fixed()
    c = f.step(signal(8, palm=True, at_recline=reclined))
    assert (c.state, c.action, c.target) == ("S3", "plan", "measured")
    assert f.step(signal(9, plan=OK)).action == "move"
    assert f.step(signal(10, aligned=True)).state == "S1"
    assert f.step(signal(11, posture_moving=True, move_toward_person=False)).target == "stored"


def test_question_closes_and_stays_closed_after_timeout():
    f = in_state("S1")
    assert f.step(signal(1, changed=True)).message == "맞출까요?"
    assert f.step(signal(2, fist=True)).state == "S9"
    f.step(signal(3))
    c = f.step(signal(14, changed=True))
    assert c.action == "hold" and c.message is None


def test_retreat_stops_before_two_seconds():
    f = retreating()
    assert f.step(signal(10.1, stopped=False)).action == "retreat"
    c = f.step(signal(10.2, fist=True, stopped=False))
    assert (c.state, c.action, c.stop_by_s) == ("S9", "hold", 11.2)
    f.step(signal(10.3))
    assert f.step(signal(13, changed=True)).state == "S9"


def test_only_new_fist_wins_over_palm():
    f = in_state("S2")
    assert not obs(0).person.fist_new
    assert f.step(signal(1, fist="yes")).state == "S2"
    assert f.step(signal(2, fist=True, palm=True)).state == "S9"
    f.step(signal(3))
    assert f.step(signal(4, fist=True, palm=True)).action == "hold"
    assert f.step(signal(5, palm=True)).action == "plan"


@pytest.mark.parametrize("event", ["head_forward", "shoulder_forward"])
def test_bad_pose_consumes_palm_without_unlocking(event):
    f = fixed()
    sample = signal(8, palm=True)
    setattr(sample.events, event, True)
    assert f.step(sample).action == "hold"
    assert f.step(signal(9, changed=True)).state == "S9"
    assert f.step(signal(10, palm=True)).action == "plan"


@pytest.mark.parametrize("loss,state", [({"link_ok": False}, "S6"), ({"external_power": False}, "outage")])
def test_descent_ignores_fist(loss, state):
    f = fixed()
    assert f.step(signal(8, fist=True, **loss)).state == state
    assert f.step(signal(9, **loss)).action == "descend"
    c = f.step(signal(10, fist=True, stopped=False, **loss))
    assert (c.state, c.action) == (state, "descend")


def test_obstacle_requires_removal_then_separate_approval():
    f = following()
    assert f.step(signal(7, gap_violation=True, fist=True)).state == "S7"
    f.step(signal(8))
    assert f.step(signal(9, fist=True)).state == "S7"
    assert f.step(signal(10, palm=True)).state == "S7"
    assert f.step(signal(11, gap_recovered=True, palm=True)).state == "S7"
    assert f.step(signal(12, fist=True, palm=True)).state == "S7"
    assert f.step(signal(13, palm=True)).state == "S1"


@pytest.mark.parametrize("fault", [{"encoder_fault": True}, {"q_now": None}])
def test_joint_confirmation_cannot_be_replaced(fault):
    f = moving()
    assert f.step(signal(3, fist=True, plan=OK, **fault)).state == "S8"
    f.step(signal(4))
    assert f.step(signal(5, fist=True, palm=True, confirm=True)).state == "S8"
    assert f.step(signal(6, palm=True)).state == "S8"
    assert f.step(signal(7, palm=True, confirm=True)).state == "S1"


def test_absence_during_stop_and_restart_restore_proposals():
    f = fixed()
    assert f.step(signal(8, absent=True)).state == "S1"
    assert f.step(signal(9, changed=True)).state == "S2"
    f.step(signal(10, fist=True))
    fresh = Fsm()
    assert fresh.step(signal(0, checks=SelfCheck(True, True, True))).state == "S1"
    assert fresh.step(signal(1, registered=True)).message == "맞출까요?"


def test_manual_follow_off_in_retreat_still_allows_proposals():
    f = following()
    assert f.step(signal(7, palm=True, at_recline=True)).state == "S10"
    assert f.step(signal(8, follow_off=True)).action == "retreat"
    assert f.step(signal(9)).state == "S1"
    assert f.step(signal(12, changed=True)).message == "맞출까요?"


def test_shortcut_keeps_its_own_release_rule():
    f = fixed()
    assert f.step(signal(8, button=True, fist=True)).state == "S9"
    assert f.step(signal(9, palm=True)).state == "S9"
    assert f.step(signal(10, palm=True)).state == "S1"
    assert f.step(signal(13, changed=True)).message == "맞출까요?"


def test_low_reserve_blocks_unlock():
    f = fixed()
    c = f.step(signal(8, palm=True, reserve_ok=False))
    assert c.action == "hold" and c.warning_sound and "전원" in c.message
    assert f.step(signal(9, changed=True)).state == "S9"
    assert f.step(signal(10, palm=True)).action == "plan"


@pytest.mark.parametrize("state, fault, recovery", [
    ("S7", {"gap_violation": True}, {"gap_recovered": True}),
    ("S8", {"encoder_fault": True}, {"confirm": True}),
])
def test_safety_stop_replaces_hold_but_approval_only_returns_to_idle(state, fault, recovery):
    f = fixed()
    assert f.step(signal(8, **fault)).state == state
    f.step(signal(9))
    assert f.step(signal(10, palm=True)).state == state   # 원인이 사라져도 확인이 필요하다
    if state == "S7":
        assert f.step(signal(11, palm=True, **recovery)).state == state
        recovery = {}
    c = f.step(signal(12, palm=True, **recovery))
    assert (c.state, c.action) == ("S1", "hold")
    assert f.step(signal(15, changed=True)).message == "맞출까요?"


def test_disconnect_replaces_hold_and_requires_reconnection_before_approval():
    f = fixed()
    assert f.step(signal(8, link_ok=False)).state == "S6"
    assert f.step(signal(9, link_ok=False)).action == "descend"
    assert f.step(signal(10, at_rest=True, palm=True)).state == "S6"
    c = f.step(signal(11, at_rest=True, palm=True))
    assert (c.state, c.action) == ("S1", "hold")
    assert f.step(signal(14, changed=True)).message == "맞출까요?"


def test_power_return_does_not_restore_hold_or_cancel_emergency_landing():
    f = fixed()
    assert f.step(signal(8, external_power=False)).state == "outage"
    assert f.step(signal(9, external_power=False)).action == "descend"
    c = f.step(signal(10, palm=True, changed=True))
    assert (c.state, c.action) == ("outage", "descend")
    assert f.step(signal(10.5, at_rest=True)).action == "hold"
    assert f.step(signal(11, at_rest=True, rest_supported=True)).action == "short"
    c = f.step(signal(12, at_rest=True, rest_supported=True, brake_shorted=True))
    assert (c.state, c.action) == ("off", "power_off")


@pytest.mark.parametrize("event", ["fist", "absent"])
def test_reserve_and_stop_together(event):
    f = moving()
    c = f.step(signal(2.1, stopped=False, reserve_ok=False, **{event: True}))
    assert c.state == ("S9" if event == "fist" else "S1")
    assert c.warning_sound and not f._follow
    for t in (2.2, 2.3, 3.5):
        assert f.step(signal(t, posture_moving=True, move_toward_person=False, plan=OK)).action == "hold"
