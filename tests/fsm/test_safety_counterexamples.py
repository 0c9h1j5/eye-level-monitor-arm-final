"""안전 논리 반례(명세 decision_fsm 9·19~23, safety 12~13). 공개판 검토에서 나온 반례를 회귀 시험으로 고정한다."""
import math

import pytest

from eye_level_arm.interfaces import Clearances, MovePlan, PersonState, PostureEvents
from eye_level_arm.safety.safety import gap_violation, normal_goal, six_axis_ok, tof_nearest

from test_fsm_recline import in_state, obs

REST = (0, 20, 56.6, 0, 0, 0)
RECLINE = (0, 20, -24.5, 36.5, 0, 0)
ZERO = (0.0,) * 6


def rad(q):
    return tuple(math.radians(v) for v in q)


def move(plan, **kw):
    return in_state("S3").step(obs(1, plan=plan, **kw))


# --- 여섯 축 형상(반례 2) ---------------------------------------------------------
@pytest.mark.parametrize("q", [(0, 20, 56.6, 0, 0, 90), (0, -35, 56.6, 4, 30, 90)])
def test_wrist_rotation_in_fold_passes_interlock_but_not_six_axis_rule(q):
    assert normal_goal(rad(q), returning=True)                 # 연동식만으로는 통과한다
    assert not six_axis_ok(rad(q))             # 메시에서 화면이 기둥·긴 팔과 닿는다
    c = move(MovePlan("ok", rad(q), q_from=rad(REST)), q_now=rad(REST))
    assert (c.state, c.action) == ("S7", "hold")


@pytest.mark.parametrize("q,ok", [
    ((0, 0, 0, 0, 93, 92), True), ((0, -35, -164.2, 48, -93, -92), True),   # J3 ≤ 0°는 손목 전 범위
    ((0, 0, 0.5, 0, 0, 1), False), ((0, 0, 10, 0, 0, 30), False),           # J3 > 0°는 J5·J6 0°만
    ((0, 20, 56.6, 0, 0, 0), True),
])
def test_six_axis_rule(q, ok):
    assert six_axis_ok(rad(q)) is ok


# --- 출발 자세(반례 11) -------------------------------------------------------------
def test_plan_without_start_pose_is_rejected():
    # 연동이 금지한 직선(기대기 → 쉬기)도 출발각을 빼면 통과하던 반례
    c = move(MovePlan("ok", rad(REST)), q_now=rad(RECLINE))
    assert (c.state, c.action) == ("S7", "hold")


def test_plan_start_must_match_encoder_pose():
    goal = rad((0, 0, 10, 0, 0, 0))
    assert move(MovePlan("ok", goal, q_from=ZERO), q_now=ZERO).action == "move"
    off = (0, 0, math.radians(0.6), 0, 0, 0)      # 0.5° 넘게 어긋남
    assert move(MovePlan("ok", goal, q_from=ZERO), q_now=off).action == "hold"
    assert move(MovePlan("ok", goal, q_from=ZERO), q_now=None).action == "hold"


# --- 고장별 해제 의무(반례 4) ---------------------------------------------------------
def test_encoder_obligation_survives_stop_input():
    f = in_state("S3")
    assert f.step(obs(0.3, encoder_fault=True)).state == "S8"
    assert f.step(obs(0.4, button=True)).state == "S9"
    f.step(obs(0.5, stopped=True))
    c = f.step(obs(0.6, palm=True, stopped=True))           # 확인 없이 손바닥만
    assert c.state == "S9" and c.message == "관절 위치를 확인하세요"
    f.step(obs(0.7, stopped=True))
    person = PersonState(True, 0.9, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1.0), (0.2, 0, 1.0), True, True, False)
    assert f.step(obs(0.9, person=person, stopped=True)).state == "S1"


def test_encoder_obligation_blocks_external_descent_after_link_loss():
    f = in_state("S3")
    f.step(obs(0.3, encoder_fault=True))
    f.step(obs(0.4, link_ok=False, stopped=False))
    c = f.step(obs(1.0, link_ok=False, stopped=True))
    assert c.state == "S6" and c.action == "hold" and c.message == "관절 위치를 확인하세요"


def test_outage_after_encoder_fault_still_descends():
    # 예외: 정전은 전원이 떨어지므로 관절 확인 의무가 남아도 내려간다(명세 decision_fsm 20)
    f = in_state("S3")
    f.step(obs(0.3, encoder_fault=True))
    f.step(obs(0.4, external_power=False, stopped=False))
    assert f.step(obs(0.5, external_power=False, stopped=True)).action == "descend"


def test_stop_deadline_missed_warns_and_does_not_release():
    f = in_state("S3")
    assert f.step(obs(0.4, button=True)).stop_by_s == pytest.approx(1.4)
    c = f.step(obs(1.5, button=True))
    assert c.warning_sound and c.message == "정지 기한 초과"
    f.step(obs(1.6))
    c = f.step(obs(1.7, palm=True))                          # 아직 멈추지 않음
    assert c.state == "S9" and c.warning_sound and c.message == "정지 기한 초과"
    f.step(obs(1.8, stopped=True))
    assert f.step(obs(1.9, palm=True, stopped=True)).state == "S1"


# --- 안착 신호 순서(반례 16) -------------------------------------------------------------
def _outage_descending():
    f = in_state("S3")
    f.step(obs(0, external_power=False, stopped=False))
    assert f.step(obs(1, external_power=False, stopped=True)).action == "descend"
    return f


def test_signals_true_before_arrival_never_cut():
    f = _outage_descending()
    f.step(obs(2, external_power=False, stopped=True, rest_supported=True, brake_shorted=True))
    for t in (3, 4, 4.9):
        c = f.step(obs(t, external_power=False, stopped=True, at_rest=True, rest_supported=True, brake_shorted=True))
        assert c.action == "hold" and c.warning_sound and c.message == "받침·단락 신호 고착 의심"


    assert f.step(obs(5, external_power=False, stopped=True, at_rest=True, rest_supported=True, brake_shorted=True)).action == "short_brake"


def test_short_response_before_command_is_stuck():
    f = _outage_descending()
    c = f.step(obs(5, external_power=False, stopped=True, at_rest=True, rest_supported=True, brake_shorted=True))
    assert c.action == "hold" and c.message == "받침·단락 신호 고착 의심"


def test_contact_then_command_then_response_cuts():
    f = _outage_descending()
    assert f.step(obs(5, external_power=False, stopped=True, at_rest=True)).action == "hold"
    assert f.step(obs(6, external_power=False, stopped=True, at_rest=True, rest_supported=True)).action == "short"
    c = f.step(obs(7, external_power=False, stopped=True, at_rest=True, rest_supported=True, brake_shorted=True))
    assert c.action == "power_off"


def test_rest_command_leaves_j1_free():
    c = _outage_descending().step(obs(2, external_power=False, stopped=True))
    assert c.rest_deg[0] is None and c.rest_deg[1:] == REST[1:]


# --- 정전 중 막힘 대기(반례 3) ---------------------------------------------------------
def test_outage_block_resumes_after_one_clear_second_without_palm():
    f = _outage_descending()
    assert f.step(obs(2, external_power=False, stopped=True, gap_violation=True)).action == "hold"
    assert f.step(obs(2.5, external_power=False, stopped=True)).action == "hold"      # 0.5 s만 빔
    assert f.step(obs(3.0, external_power=False, stopped=True)).action == "descend"   # 1 s 비면 손바닥 없이


def test_outage_block_limit_switches_to_short_brake():
    f = _outage_descending()
    assert f.step(obs(2, external_power=False, stopped=True, gap_violation=True)).action == "hold"
    assert f.step(obs(4.9, external_power=False, stopped=True, gap_violation=True)).action == "hold"
    c = f.step(obs(5.0, external_power=False, stopped=True, gap_violation=True))
    assert c.action == "short_brake" and c.warning_sound
    assert f.step(obs(9, external_power=False, stopped=True)).action == "short_brake"   # 되돌리지 않는다


def test_reserve_monitor_estimate_shortens_wait():
    f = _outage_descending()
    c = f.step(obs(2, external_power=False, stopped=True, gap_violation=True, reserve_wait_s=0.0))
    assert c.action == "short_brake"


# --- 머리 내밀기(반례 12) -----------------------------------------------------------------
def test_head_forward_notifies_once_and_does_not_move():
    f = in_state("S2")
    c = f.step(obs(1, palm=True, events=PostureEvents(False, True, False, False)))
    assert (c.state, c.action) == ("S1", "hold") and c.message
    assert f.step(obs(2, palm=True, events=PostureEvents(False, True, False, False))).message is None


def test_head_forward_stops_a_move():
    f = in_state("S3")
    c = f.step(obs(1, plan=MovePlan("ok", ZERO, q_from=ZERO), events=PostureEvents(False, True, False, False)))
    assert (c.state, c.action) == ("S1", "hold")


# --- 정지 입력 장치(반례 15) ----------------------------------------------------------------
def test_dead_stop_input_device_stops():
    f = in_state("S3")
    c = f.step(obs(1, stop_input_ok=False))
    assert c.state == "S9" and c.warning_sound and c.message == "정지 입력 장치를 확인하세요"
    f.step(obs(1.5, stopped=True))
    assert f.step(obs(2, palm=True, stopped=True)).state == "S1"


# --- 센서 값에서 정지까지(반례 14) ------------------------------------------------------------
@pytest.mark.parametrize("readings,ages,faults", [
    ([0.5, 0.5], [0.02, 0.5], None),         # 오래된 값
    ([0.5, 0.5], [0.02, 0.02], [False, True]),  # 고장 표시
    ([0.5, None], [0.02, 0.02], None),        # 값 없음
])
def test_sensor_value_age_and_fault_end_in_stop(readings, ages, faults):
    far = Clearances(0.5, 0.5)
    violation = gap_violation(Clearances(tof_nearest(readings, ages, faults), 0.5), far, 0.02)
    assert violation
    c = in_state("S3").step(obs(1, plan=MovePlan("ok", ZERO, q_from=ZERO), gap_violation=violation))
    assert (c.state, c.action) == ("S7", "hold")


def test_fresh_sensor_values_allow_move():
    far = Clearances(0.5, 0.5)
    violation = gap_violation(Clearances(tof_nearest([0.5, 0.6], [0.02, 0.05], [False, False]), 0.5), far, 0.02)
    assert not violation
    assert in_state("S3").step(obs(1, plan=MovePlan("ok", ZERO, q_from=ZERO), gap_violation=violation)).action == "move"
