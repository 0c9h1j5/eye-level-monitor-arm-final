"""따라가기(D03 R-25, D06-5, 명세 decision_fsm 13~18).

손바닥 한 번으로 켜면 자세가 바뀌어도 다시 묻지 않는다. 사람에게서 멀어지는 이동(일어서기)은 알아챈 관측에서 바로,
다가가는 이동(기대기·앉기)과 판정할 수 없는 이동은 새 자세가 1 s 유지된 뒤 출발한다.
"""
from eye_level_arm.config import load_config
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, PostureEvents

from test_fsm_recline import in_state, obs

HOLD = load_config()["follow"]["approach_hold_s"]
OK = MovePlan("ok", (0, 0, 0, 0, 0, 0), q_from=(0.0,) * 6)


def following(t=1.0):
    """첫 맞춤(제안 → 손바닥 → 이동 → 기준 진입)을 마쳐 따라가기가 켜진 S1."""
    f = in_state("S2")
    c = f.step(obs(t, palm=True))
    assert (c.state, c.action) == ("S3", "plan")
    assert f.step(obs(t + 0.1, plan=OK)).action == "move"
    assert f.step(obs(t + 5.0, aligned=True, stopped=True)).state == "S1"   # 기준에 들어와 멈춤
    return f


def test_follow_is_off_until_palm():
    f = in_state("S1")
    c = f.step(obs(1.0, changed=True, move_toward_person=True, posture_held_s=HOLD))
    assert (c.state, c.message) == ("S2", "맞출까요?")        # 꺼져 있으면 기존처럼 묻는다


def test_restarted_machine_starts_with_follow_off():
    assert Fsm()._follow is False


def test_standing_up_starts_at_once_toward_stored_eye_height():
    f = following()
    c = f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    assert (c.state, c.action, c.target) == ("S3", "plan", "stored")
    assert c.message is None                                   # 묻지 않는다


def test_approach_waits_one_second_of_held_posture():
    f = following()
    assert f.step(obs(20.0, posture_moving=True, move_toward_person=True)).action == "hold"
    assert f.step(obs(20.5, move_toward_person=True, posture_held_s=0.5)).state == "S1"
    c = f.step(obs(21.0, move_toward_person=True, posture_held_s=HOLD))
    assert (c.state, c.action, c.target) == ("S3", "plan", "measured")


def test_unknown_direction_is_treated_as_approach():
    f = following()
    assert f.step(obs(20.0, posture_moving=True, move_toward_person=None)).state == "S1"
    assert f.step(obs(21.0, posture_held_s=HOLD)).action == "plan"


def test_three_second_posture_event_also_counts():
    f = following()
    c = f.step(obs(20.0, changed=True, move_toward_person=False))
    assert (c.state, c.target) == ("S3", "stored")


def test_no_change_no_move():
    f = following()
    assert f.step(obs(20.0, posture_held_s=5.0)).action == "hold"


def test_stand_correction_replans_once_with_measured_eye():
    f = following()
    f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    assert f.step(obs(20.1, plan=OK, posture_moving=True)).action == "move"
    c = f.step(obs(23.0, plan=OK, posture_held_s=HOLD))
    assert (c.state, c.action, c.target) == ("S3", "plan", "measured")
    assert f.step(obs(23.1, plan=OK, posture_held_s=HOLD + 0.1, stopped=True)).action == "move"   # 보정은 한 번(멈춘 것을 본 뒤 출발)
    assert f.step(obs(25.0, aligned=True)).state == "S1"


def test_aligned_before_correction_needs_none():
    f = following()
    f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    assert f.step(obs(23.0, aligned=True)).state == "S1"
    assert f.step(obs(24.0, posture_held_s=HOLD)).action == "hold"


def test_person_coming_back_stops_then_replans_after_hold():
    f = following()
    f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    f.step(obs(20.1, plan=OK))
    c = f.step(obs(21.0, plan=OK, person_closing=True))
    assert (c.state, c.action) == ("S1", "hold")
    assert f.step(obs(21.5, posture_held_s=0.5)).action == "hold"
    c = f.step(obs(22.0, posture_held_s=HOLD))
    assert (c.state, c.target) == ("S3", "measured")


def test_follow_off_input_stops_and_asks_again_later():
    f = following()
    c = f.step(obs(20.0, follow_off=True))
    assert (c.state, c.message) == ("S1", "따라가기를 껐습니다")
    c = f.step(obs(30.0, changed=True, move_toward_person=False))
    assert c.state == "S2"                                     # 다시 제안·손바닥


def test_follow_off_during_move_stops():
    f = following()
    f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    c = f.step(obs(20.1, plan=OK, follow_off=True))
    assert (c.state, c.action) == ("S1", "hold")


def test_stop_input_turns_follow_off():
    f = following()
    assert f.step(obs(20.0, button=True)).state == "S9"
    f.step(obs(21.0, stopped=True))                                    # 정지 확인이 승인보다 먼저(명세 decision_fsm 22)
    assert f.step(obs(22.0, palm=True, stopped=True)).state == "S1"          # 해제 뒤 정지 확인·새 손바닥으로 S1
    assert f._follow is False
    assert f.step(obs(30.0, changed=True, move_toward_person=False)).state == "S2"


def test_link_loss_turns_follow_off():
    f = following()
    assert f.step(obs(20.0, link_ok=False)).state == "S6"
    assert f._follow is False


def test_outage_turns_follow_off():
    f = following()
    assert f.step(obs(20.0, external_power=False)).state == "outage"
    assert f._follow is False


def test_absence_turns_follow_off():
    f = following()
    f.step(obs(20.0, absent=True))
    assert f._follow is False
    f.step(obs(30.0))
    assert f.step(obs(31.0, changed=True, move_toward_person=False)).state == "S2"


def test_lean_is_warned_not_followed():
    f = following()
    c = f.step(obs(20.0, posture_moving=True, move_toward_person=True,
                   events=PostureEvents(False, False, False, True)))
    assert c.warning_sound and c.state == "S1" and c.action == "hold"
    c = f.step(obs(21.0, posture_held_s=HOLD, events=PostureEvents(False, False, False, True)))
    assert c.action == "hold"


def test_gap_violation_still_stops_follow_move():
    f = following()
    f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    c = f.step(obs(20.1, plan=OK, gap_violation=True))
    assert (c.state, c.action) == ("S7", "hold")


def test_low_reserve_blocks_follow_start():
    f = following()
    c = f.step(obs(20.0, posture_moving=True, move_toward_person=False, reserve_ok=False))
    assert c.state == "S1" and c.warning_sound and c.action == "hold"


def test_blocked_stand_path_from_recline_falls_back_to_retreat():
    f = following()
    c = f.step(obs(20.0, posture_moving=True, move_toward_person=False, at_recline=True))
    assert c.target == "stored"
    c = f.step(obs(20.1, plan=MovePlan("blocked", None)))
    assert (c.state, c.action) == ("S10", "retreat")


def test_blocked_path_elsewhere_still_goes_to_s7():
    f = following()
    f.step(obs(20.0, posture_moving=True, move_toward_person=False))
    assert f.step(obs(20.1, plan=MovePlan("blocked", None))).state == "S7"


def test_palm_at_recline_still_retreats_when_follow_off():
    f = in_state("S1")
    assert f.step(obs(1.0, palm=True, at_recline=True)).state == "S10"
