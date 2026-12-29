"""3차 재검수 반례(상태 기계). 판단 순서와 관측 이력(명세 decision_fsm 5·9·21·22·26)."""
import copy
import math

import pytest

from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, Observation, PersonState, PostureEvents, SelfCheck

Z = (0.0,) * 6
DT = 0.002


def frame(t, **kw):
    person = PersonState(True, t, (0.0, -0.8, 0.5), (0.0, 1.0, 0.0), (-0.2, -0.8, 0.1), (0.2, -0.8, 0.1),
                         kw.pop("palm", False), False, False)
    base = dict(t=t, person=person, events=PostureEvents(kw.pop("change", False), False, False, False),
                last_heartbeat_s=t, button=False, encoder_fault=False, gap_violation=False, gap_recovered=False,
                plan=None, aligned=False, q_now=Z, stopped=True)
    return Observation(**(base | kw))


def ready():
    """자기 점검 → 등록 → 손바닥으로 S3 계획 요청까지."""
    f = Fsm()
    for t, kw in [(-1.0, dict(checks=SelfCheck(True, True, True))), (-0.7, dict(registered=True)), (-0.3, dict(palm=True))]:
        c = f.step(frame(t, **kw))
    assert c.action == "plan"
    return f


def run_2ms(f, n, make):
    out = []
    for k in range(n):
        t = round(k * DT, 6)
        out.append((t, f.step(frame(t, **make(k)))))
    return out


OUT = dict(external_power=False, last_heartbeat_s=None)


# --- 2. 안착 판정은 실제로 보낸 명령과 끊기지 않은 순서로만 -----------------------------------------------
def test_contact_before_stop_never_cuts():
    # 2.000 s 도착, 2.040 s 접촉, 2.100 s 정지, 2.120 s 응답. 접촉이 정지보다 먼저라 순서가 아니다.
    f = ready()
    out = run_2ms(f, 3000, lambda k: OUT | dict(at_rest=k >= 1000, stopped=k < 50 or k >= 1050,
                                                 rest_supported=k >= 1020, brake_shorted=k >= 1060))
    actions = {c.action for _, c in out}
    assert "power_off" not in actions and "short" not in actions
    assert any(c.message == "받침·단락 신호 고착 의심" for _, c in out)


def test_old_command_after_lost_contact_does_not_cut():
    f = ready()
    seq = [(0, {}), (0.02, {}), (4.2, dict(at_rest=True)), (4.24, dict(at_rest=True, rest_supported=True))]
    for t, kw in seq:
        c = f.step(frame(t, **OUT, **kw))
    assert c.action == "short"
    assert f.step(frame(4.26, **OUT)).action == "hold"                        # 도착·접촉이 사라짐
    c = f.step(frame(4.28, **OUT, at_rest=True, rest_supported=True, brake_shorted=True))
    assert c.action != "power_off"                                               # 옛 명령으로 차단하지 않는다


def test_brake_from_budget_never_turns_into_hidden_short():
    # 4 s 막힘으로 단락 제동에 들어간 뒤 받침 신호가 와도 short 출력이 없으므로 차단하지 않는다.
    f = ready()
    out = run_2ms(f, 3000, lambda k: OUT | dict(gap_violation=k <= 2060, at_rest=k >= 2600,
                                                 rest_supported=k >= 2620, brake_shorted=k >= 2630))
    assert [c.action for _, c in out if c.action in ("short", "power_off")] == []
    assert f.track.short_cmd_t is None
    assert out[-1][1].action == "short_brake"


def test_clean_landing_cuts_after_real_short_and_response():
    f = ready()
    for t, kw, want in [(0, {}, "hold"), (0.02, {}, "descend"), (4.2, dict(at_rest=True), "hold"),
                        (4.24, dict(at_rest=True, rest_supported=True), "short"),
                        (4.26, dict(at_rest=True, rest_supported=True, brake_shorted=True), "power_off")]:
        assert f.step(frame(t, **OUT, **kw)).action == want


def test_landed_on_external_power_then_outage_continues_sequence():
    # 외장 전원으로 쉬는 자세에 앉아 접촉 상승을 본 뒤 정전되면 단락 명령부터 이어 간다(전원을 켤 때부터 받침 위와 구별).
    f = ready()
    rest = dict(at_rest=True, rest_supported=True)
    for t, kw, want in [(0.0, dict(at_rest=True), "hold"), (0.1, rest, "hold"), (0.2, rest | OUT, "hold"),
                        (0.3, rest | OUT, "short"), (0.4, rest | OUT | dict(brake_shorted=True), "power_off")]:
        assert f.step(frame(t, **kw)).action == want, t


def test_parked_from_power_on_is_known_limit_and_never_cut():
    # 접촉이 꺼진 것을 한 번도 보지 못한 채 정전(전원을 켤 때부터 받침 위) → 고착과 구별 못 함. 차단하지 않는다.
    f = Fsm()
    f.step(frame(-1.0, checks=SelfCheck(True, True, True), at_rest=True, rest_supported=True))
    for t in (0.0, 0.02, 33.0):
        c = f.step(frame(t, at_rest=True, rest_supported=True, brake_shorted=t > 1, **OUT))
        assert c.action != "power_off"


# --- 3. 정전 직전의 정지 원인과 4초 경계 ----------------------------------------------------------------
@pytest.mark.parametrize("cause", ["gap_violation", "button"])
def test_stop_cause_just_before_outage_is_counted(cause):
    f = ready()
    out = run_2ms(f, 2600, lambda k: dict(external_power=k == 0, last_heartbeat_s=0.0 if k > 0 else 0.0,
                                          **{cause: k == 0}))
    brake = next(t for t, c in out if c.action == "short_brake")
    assert brake <= 4.002 + 1e-9
    assert f.track.wait_used <= 4.0 + 1e-9


@pytest.mark.parametrize("clear_at,expect", [(2.998, "descend"), (3.0, "short_brake"), (3.002, "short_brake")])
def test_four_second_boundary_brake_comes_first(clear_at, expect):
    f = ready()
    out = dict(run_2ms(f, 2101, lambda k: OUT | dict(gap_violation=k * DT <= clear_at + 1e-8)))
    assert out[4.0].action == expect
    assert f.track.wait_used <= 4.0 + 1e-9


def test_repeated_block_and_clear_never_exceeds_four_seconds():
    f = ready()
    out = run_2ms(f, 2700, lambda k: OUT | dict(collision=k % 1150 < 550))
    first = next(t for t, c in out if c.action == "short_brake")
    assert first <= 4.21 and f.track.wait_used <= 4.0 + 1e-9
    assert all(c.action == "short_brake" for t, c in out if t >= first)


# --- 4. 한 표본 정지 뒤 다시 움직이면 재승인하지 않는다 ------------------------------------------------------
@pytest.mark.parametrize("held,released", [(True, True), (False, False)])
def test_one_tick_stop_does_not_release(held, released):
    f = ready()
    out = run_2ms(f, 800, lambda k: dict(button=k < 10, stopped=(k >= 50) if held else (k == 50),
                                         palm=k in (600, 700), change=k == 650))
    states = {c.state for _, c in out}
    assert ("S1" in states) is released
    if not released:
        assert any(c.message == "정지 기한 초과" for _, c in out)       # 다시 움직이면 정지를 다시 요구한다


# --- 5. 진행 중 엔코더, 값이 같은 사본, 형식 오류 --------------------------------------------------------
def plan():
    return MovePlan("ok", (0.12, 0.0, 0.0, 0.0, 0.0, 0.0), q_from=Z, durations_s=(4.0,))


@pytest.mark.parametrize("flag,state,action", [
    ("same", "S3", "move"), ("copy", "S3", "move"), ("current_nan", "S8", "hold"), ("current_none", "S8", "hold"),
    ("duration_nan", "S7", "hold"), ("goal_bad", "S7", "hold"), ("goal_none_element", "S7", "hold"),
    ("waypoints_none", "S7", "hold"), ("goal_short", "S7", "hold"), ("new_content_while_moving", "S3", "hold")])
def test_progress_checks(flag, state, action):
    f = ready()
    p = plan()
    assert f.step(frame(0, plan=p)).action == "move"
    now = (0.04, 0, 0, 0, 0, 0)
    if flag == "copy":
        p = copy.deepcopy(p)
    if flag == "current_nan":
        now = (0, 0, math.nan, 0, 0, 0)
    if flag == "current_none":
        now = None
    if flag == "duration_nan":
        p.durations_s = (math.nan,)
    if flag == "goal_bad":
        p.q_goal = tuple(math.radians(v) for v in (0, 20, 56.6, 0, 3, 7))
    if flag == "goal_none_element":
        p.q_goal = (None, 0, 0, 0, 0, 0)
    if flag == "waypoints_none":
        p.waypoints = None
    if flag == "goal_short":
        p.q_goal = (0, 0)
    if flag == "new_content_while_moving":
        p.durations_s, now = (5.0,), Z                                     # 값은 맞지만 아직 멈추지 않음
    c = f.step(frame(1.6, plan=p, q_now=now, stopped=False))
    assert (c.state, c.action) == (state, action)
    assert f.guard_trips == 0


def test_new_content_starts_after_stop_is_seen():
    f = ready()
    p = plan()
    assert f.step(frame(0, plan=p, stopped=False)).action == "move"
    p2 = MovePlan("ok", (0.12, 0.0, 0.0, 0.0, 0.0, 0.0), q_from=Z, durations_s=(5.0,))
    assert f.step(frame(0.1, plan=p2, stopped=False)).action == "hold"
    assert f.step(frame(0.2, plan=p2, stopped=True)).action == "move"


@pytest.mark.parametrize("field,value", [("person", None), ("events", None), ("t", math.nan), ("q_now", "abc"),
                                         ("plan", 42), ("button", None), ("reserve_wait_s", "x")])
def test_malformed_observation_never_raises(field, value):
    f = ready()
    o = frame(0.0)
    setattr(o, field, value)
    c = f.step(o)
    assert c.action in ("hold", "move", "plan") and f.guard_trips == 0


@pytest.mark.parametrize("condition", [dict(stopped=False), dict(at_rest=True, rest_supported=True)])
def test_day13_all_hold_counts(condition):
    out = run_2ms(ready(), 2001, lambda k: OUT | condition)
    assert out[-2][1].action == "hold"
    assert out[-1][1].action == "short_brake"


def test_day13_old_obstacle_requires_palm():
    f = ready()
    f.step(frame(0, gap_violation=True))
    for k in range(1, 600):
        assert f.step(frame(k*DT, external_power=False, gap_violation=k < 3,
                            gap_recovered=k >= 3)).action == "hold"
    assert f.step(frame(1.2, external_power=False, palm=True, gap_recovered=True)).action == "descend"


def test_day13_simultaneous_support():
    out = run_2ms(ready(), 4, lambda k: OUT | dict(stopped=k >= 2, at_rest=k >= 2,
                                                 rest_supported=k >= 2, brake_shorted=k >= 3))
    assert all(c.action == "hold" for _, c in out)


def test_refusal_uses_reserve_feedback_immediately():
    f = Fsm(descent_refusal=lambda t: "경로 미확인")
    assert f.step(frame(0., **OUT)).action == "hold"
    brake = f.step(frame(DT, **OUT, reserve_wait_s=0.))
    assert brake.action == "short_brake" and brake.warning_sound
    assert f.step(frame(2*DT, **OUT, at_rest=True)).action == "short_brake"
