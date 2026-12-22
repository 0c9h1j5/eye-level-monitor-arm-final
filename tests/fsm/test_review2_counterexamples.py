"""공개 전 재검수의 반례와 같은 종류(명세 decision_fsm 5·9·21·22·26). 반례 하나가 아니라 첫 관측 프레임, 처음부터 켜진 신호,
NaN·무한대, 길이, 승인 뒤 바뀐 계획, 해제와 재막힘 반복, 정지 확인 전 승인을 함께 막는다."""
import math

import pytest

from eye_level_arm.control.motion import route_command
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, SelfCheck

from test_fsm_recline import obs

Z = (0.0,) * 6
GOAL = (0.1, 0.0, 0.0, 0.0, 0.0, 0.0)
OUT = dict(external_power=False, link_ok=False)


def moving_fsm():
    """등록 뒤 손바닥으로 S3에 든 상태 기계(재검수 probes.py의 init과 같은 순서)."""
    f = Fsm()
    f.step(obs(-3, checks=SelfCheck(True, True, True)))
    f.step(obs(-2, registered=True))
    assert f.step(obs(-1, palm=True)).state == "S3"
    return f


def plan(d=5.0, start=Z, goal=GOAL):
    return MovePlan("ok", goal, q_from=start, durations_s=(d,))


# --- 1. 안착 신호: 정전 첫 관측부터 켜진 접촉·단락으로는 차단하지 않는다 -----------------------------------
@pytest.mark.parametrize("stuck", [dict(rest_supported=True), dict(brake_shorted=True),
                                   dict(rest_supported=True, brake_shorted=True)])
def test_signal_on_from_first_outage_frame_never_cuts(stuck):
    f = moving_fsm()
    seq = [(0, {}), (0.1, dict(at_rest=True)), (0.2, dict(at_rest=True, brake_shorted=True)),
           (0.3, dict(at_rest=True, rest_supported=True, brake_shorted=True))]
    for t, kw in seq:
        c = f.step(obs(t, stopped=True, **{**OUT, **stuck, **kw}))
        assert c.action not in ("short", "power_off"), (t, c)
    assert c.message == "받침·단락 신호 고착 의심" and c.warning_sound


def test_contact_on_while_waiting_for_stop_is_stuck():
    f = moving_fsm()
    f.step(obs(0, stopped=False, **OUT))
    f.step(obs(0.1, stopped=False, rest_supported=True, **OUT))          # 정지 대기 중에 켜짐
    for t in (0.2, 0.3, 0.4):
        c = f.step(obs(t, stopped=True, at_rest=True, rest_supported=True, brake_shorted=(t > 0.25), **OUT))
        assert c.action not in ("short", "power_off")


def test_short_response_must_rise_after_command():
    f = moving_fsm()
    f.step(obs(0, stopped=True, **OUT))
    assert f.step(obs(1, stopped=True, **OUT)).action == "descend"
    f.step(obs(2, stopped=True, at_rest=True, **OUT))
    assert f.step(obs(3, stopped=True, at_rest=True, rest_supported=True, **OUT)).action == "short"
    c = f.step(obs(4, stopped=True, at_rest=True, rest_supported=True, brake_shorted=True, **OUT))
    assert c.action == "power_off"


# --- 2. 정전 대기 예산: 첫 프레임부터 세고, 해제와 재막힘을 반복해도 누적한다 ------------------------------
def test_block_on_first_outage_frame_is_counted_then_resumes():
    f = moving_fsm()
    assert f.step(obs(0, stopped=True, gap_violation=True, **OUT)).action == "hold"
    assert f.step(obs(0.1, stopped=True, **OUT)).action == "hold"
    assert f.step(obs(1.1, stopped=True, **OUT)).action == "descend"      # 1 s 비면 손바닥 없이 이어 내려감


def test_reserve_zero_while_holding_brakes_in_any_branch():
    f = moving_fsm()
    f.step(obs(0, stopped=True, gap_violation=True, **OUT))
    c = f.step(obs(0.5, stopped=True, reserve_wait_s=0.0, **OUT))       # 막힘은 풀렸지만 해제 확인 대기 중
    assert c.action == "short_brake" and c.warning_sound


def test_repeated_block_and_release_accumulates_wait():
    f = moving_fsm()
    actions = []
    for k in range(126):
        t = round(k / 10, 1)
        c = f.step(obs(t, stopped=True, gap_violation=(k % 42 < 31), **OUT))
        actions.append((t, c.action))
    braked = [t for t, a in actions if a == "short_brake"]
    assert braked and braked[0] <= 4.25   # 막힘 3.0 s + 해제 확인 1.0 s로 4 s를 다 쓰고, 다음 막힘(4.2 s)에서 바로 제동
    assert all(a == "short_brake" for t, a in actions if t >= braked[0])  # 되돌리지 않음
    assert not any(a == "descend" for t, a in actions if t > braked[0])


def test_single_first_frame_block_still_descends_and_finishes():
    f = moving_fsm()
    acts = [f.step(obs(round(j / 10, 1), stopped=True, gap_violation=(j == 0), **OUT)).action for j in range(312)]
    assert "descend" in acts and "short_brake" not in acts


# --- 3. 정지 확인 전의 새 승인은 받지 않는다 --------------------------------------------------------------
def test_release_before_stop_confirmation_cannot_restart():
    f = moving_fsm()
    seq = [(0, dict(button=True)), (0.1, {}), (0.2, dict(palm=True)), (0.3, dict(changed=True)),
           (0.4, dict(palm=True)), (1.2, dict(plan=plan()))]
    for t, kw in seq:
        c = f.step(obs(t, stopped=False, **kw))
    assert c.state == "S9" and c.action == "hold"
    assert c.warning_sound and c.message == "정지 기한 초과"


def test_approval_must_come_after_stop_confirmation():
    f = moving_fsm()
    f.step(obs(0, button=True))
    f.step(obs(0.1))
    assert f.step(obs(0.2, palm=True, stopped=True)).state == "S9"       # 정지 확인과 같은 관측의 손바닥
    assert f.step(obs(0.3, stopped=True)).state == "S9"
    assert f.step(obs(0.4, palm=True, stopped=True)).state == "S1"


@pytest.mark.parametrize("cause", [dict(gap_violation=True), dict(collision=True), dict(encoder_fault=True)])
def test_every_stop_cause_needs_real_stop(cause):
    f = moving_fsm()
    f.step(obs(0, plan=plan(), q_now=Z))
    f.step(obs(0.1, **cause))
    for t in (0.2, 0.3):
        c = f.step(obs(t, palm=True, gap_recovered=True, stopped=False))
    assert c.state in ("S7", "S8") and c.action == "hold"


# --- 4. 계획 입력: NaN·무한대·길이·승인 뒤 변경 -------------------------------------------------------
BAD_PLANS = [
    ("duration NaN", plan(math.nan)), ("duration inf", plan(math.inf)), ("duration 0", plan(0.0)),
    ("duration negative", plan(-1.0)), ("durations too many", MovePlan("ok", GOAL, q_from=Z, durations_s=(5.0, 5.0))),
    ("goal NaN", plan(goal=(0, 0, math.nan, 0, 0, 0))), ("goal short", plan(goal=(0.1, 0, 0, 0, 0))),
    ("start inf", plan(start=(0, 0, math.inf, 0, 0, 0))),
    ("waypoint NaN", MovePlan("ok", GOAL, q_from=Z, waypoints=((math.nan,) * 6,), durations_s=(5.0, 5.0))),
]


@pytest.mark.parametrize("name,p", BAD_PLANS)
def test_bad_plan_numbers_are_rejected(name, p):
    c = moving_fsm().step(obs(0, plan=p, q_now=Z))
    assert (c.state, c.action) == ("S7", "hold"), name


@pytest.mark.parametrize("q_now", [(0, 0, math.nan, 0, 0, 0), (0, 0, math.inf, 0, 0, 0), (0, 0, 0, 0, 0), None])
def test_bad_encoder_pose_is_rejected(q_now):
    c = moving_fsm().step(obs(0, plan=plan(), q_now=q_now))
    assert (c.state, c.action) == ("S7", "hold")


def test_plan_changed_after_approval_is_revalidated_and_rejected():
    f = moving_fsm()
    p = plan()
    assert f.step(obs(0, plan=p, q_now=Z)).action == "move"
    p.q_goal = tuple(math.radians(v) for v in (0, 20, 56.6, 0, 0, 75))   # 승인한 객체의 목표를 바꿔 다시 보냄
    c = f.step(obs(0.1, plan=p, q_now=None))
    assert (c.state, c.action) == ("S7", "hold")


def test_approval_is_dropped_after_interruption():
    f = moving_fsm()
    p = plan()
    assert f.step(obs(0, plan=p, q_now=Z)).action == "move"
    f.step(obs(0.1, plan=p, events=__import__("eye_level_arm.interfaces", fromlist=["PostureEvents"]).PostureEvents(False, True, False, False)))
    f.state = "S3"                                                         # 다시 S3로 와도
    assert f.step(obs(0.2, plan=p, q_now=(0, 0, 0.2, 0, 0, 0))).action == "hold"   # 옛 승인을 쓰지 않고 다시 검사(출발각 불일치)


@pytest.mark.parametrize("dur", [math.nan, math.inf, 0.0, -1.0])
def test_route_command_rejects_bad_durations(dur):
    with pytest.raises(ValueError):
        route_command(Z, [GOAL], [dur], 0.0)


def test_sensor_fault_given_as_iterator_is_not_lost():
    from eye_level_arm.safety.safety import tof_nearest
    assert math.isnan(tof_nearest([1, 1], [0, 0], iter([True, False])))
    assert math.isnan(tof_nearest([1, 1], [0, 0], iter([False])))             # 길이 다름
