"""정지 확인, 전원 선택, 휴식 목표와 구동 차단 순서."""
import subprocess
import sys
from pathlib import Path

import pytest

from eye_level_arm.config import load_config
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.io.pc import PCLink
from eye_level_arm.interfaces import Clearances, SelfCheck
from eye_level_arm.safety.safety import gap_violation

ROOT = Path(__file__).resolve().parents[2]
REST = (None, 20, 56.6, 0, 0, 0)  # 쉬는 자세 명령(D06-3): J1은 돌아간 채 안착해도 된다(None = 지금 각도 유지, 명세 decision_fsm 19)
D = load_config()["power"]["descent_s"]  # 정전 복귀 도착 기한(R-19)
SAFE = dict(at_rest=True, rest_supported=True, brake_shorted=True)  # 도착·받침 지지·단락 전환 확인
CONTACT = dict(at_rest=True, rest_supported=True)  # 접촉 상승: 이 관측에서 단락 명령이 나가고, 다음 관측의 단락 응답으로 차단한다
PRE = 0.001  # 접촉 관측을 차단 관측보다 이만큼 앞에 둔다


@pytest.fixture(params=["S1", "S2", "S3", "S10"])
def arm(request, sample):
    f = Fsm()
    f.step(sample(-1, checks=SelfCheck(True, True, True)))
    f.state = request.param
    return f


def test_usb_loss_stop_external_descent_reconnect(arm, sample):
    pc = PCLink()
    pc.receive(2.0)
    c = arm.step(sample(2.4, last_heartbeat_s=pc.last_heartbeat_s, stopped=False, palm=True))
    assert (c.state, c.action, c.power, c.stop_by_s) == ("S6", "hold", "external", 3.0)
    c = arm.step(sample(3, last_heartbeat_s=2))
    assert (c.action, c.rest_deg, c.power) == ("descend", REST, "external")
    assert c.remaining_s is None
    assert arm.step(sample(12, last_heartbeat_s=2, at_rest=True)).action == "hold"
    pc.receive(13)
    c = arm.step(sample(13, last_heartbeat_s=pc.last_heartbeat_s, palm=True, at_rest=True))
    assert (c.state, c.action, c.power) == ("S6", "hold", "external")
    assert arm.step(sample(14, at_rest=True)).state == "S6"
    assert arm.step(sample(15, at_rest=True, palm=True)).state == "S1"


def test_no_descent_until_stopped_even_past_deadline(arm, sample):
    arm.step(sample(0.4, last_heartbeat_s=0, stopped=False))
    c = arm.step(sample(1.01, last_heartbeat_s=0, stopped=False))
    assert c.action == "hold" and c.warning_sound and c.stop_by_s == 1.0


def test_outage_overrides_link_loss_and_requires_arrival(arm, sample):
    def step(t, **kw):
        return arm.step(sample(t, external_power=False, last_heartbeat_s=None, **kw))
    c = step(0, stopped=False)
    assert (c.action, c.power) == ("hold", "reserve")
    c = step(1)
    assert (c.action, c.rest_deg, c.remaining_s) == ("descend", REST, D)
    assert step(D + 0.999).action == "descend"
    assert step(D + 1, at_rest=False).action != "power_off"
    assert step(D + 2 - 2*PRE, at_rest=True).action == "hold"
    assert step(D + 2 - PRE, **CONTACT).action == "short"
    c = step(D + 2, **SAFE)
    assert (c.action, c.power) == ("power_off", "off")
    assert c.warning_sound and c.message == "복귀 확인 지연"  # 기한을 넘긴 확인은 경고한다(기록 함수 미구현)
    assert arm.step(sample(D + 3, palm=True)).action == "power_off"


@pytest.mark.parametrize("block", ["gap_violation", "collision", "encoder_fault", "button"])
@pytest.mark.parametrize("external", [True, False])
def test_blocked_descent_stops_and_warns(sample, block, external):
    f = Fsm()
    f.step(sample(-1, checks=SelfCheck(True, True, True)))
    f.state = "S3"
    def step(t, **kw):
        return f.step(sample(t, external_power=external, last_heartbeat_s=None, **kw))
    step(0)
    assert step(1).action == "descend"
    c = step(2, **{block: True})
    assert c.action == "hold" and c.message and c.warning_sound
    assert c.power == ("external" if external else "reserve")
    assert step(4.9, **{block: True}).action == "hold"
    assert step(5.9, **{block: True}).action == ("hold" if external else "short_brake")
    # 정전에서는 버틸 수 있는 시간(4 s)을 넘기면 세 관절 단락 제동으로 넘어간다(명세 decision_fsm 21)
    assert step(12, **{block: True}).action == ("hold" if external else "short_brake")


@pytest.mark.parametrize("external", [True])  # 정전은 1 s 비면 손바닥 없이 이어 내려간다(test_outage_block_*)
def test_descent_waits_for_new_approval_after_obstacle_removal(sample, external):
    # R-08: 경로가 막히면 멈춰 경고한다. 물건 제거 후 새 승인을 받는다.
    # R-19: 두 하강 모두 막히면 멈춰 모터로 버티며 경고한다.
    f = Fsm()
    f.step(sample(-1, checks=SelfCheck(True, True, True)))
    f.state = "S3"
    def step(t, **kw):
        if external and t < 24:
            kw.setdefault("last_heartbeat_s", None)
        return f.step(sample(t, external_power=external, **kw))
    step(0)
    assert step(1).action == "descend"
    assert step(3, gap_violation=True, palm=True).warning_sound
    assert step(23, palm=True).action == "hold"  # 제거 확인 전
    assert step(23.5, gap_recovered=True, palm=True).action == "hold"  # 제거 확인과 같은 관측
    assert step(24, palm=external).action == "hold"  # PC 재연결 순간의 신호는 무시
    assert step(25, stopped=False, palm=True).action == "hold"
    assert step(26, palm=True).action == "hold"  # 정지 확인과 같은 관측
    assert step(27).action == "hold"
    c = step(28, palm=True)
    assert (c.action, c.power, c.remaining_s) == (
        "descend", "external" if external else "reserve", None if external else D - 2,
    )
    if not external:
        assert step(29, at_rest=True, stopped=False).action == "hold"
        assert step(30 - 2*PRE, at_rest=True).action == "hold"
        assert step(30 - PRE, **CONTACT).action == "short"
        assert step(30, **SAFE).action == "power_off"  # 도착·정지·지지 확인 즉시, 남은 기한은 기다리지 않는다


@pytest.mark.parametrize("external", [False, True])
@pytest.mark.parametrize("button", [True, False])
def test_descent_rejects_palm_with_first_stop_confirmation_or_button_release(sample, external, button):
    # R-08: 경로가 막히면 멈춰 경고한다. 물건 제거 후 새 승인을 받는다.
    # R-12: 버튼을 풀고 그 뒤에 새 손바닥 신호가 있어야 다시 움직인다.
    # R-19: 두 하강 모두 막히면 멈춰 모터로 버티며 경고한다.
    f = Fsm()
    f.step(sample(0, checks=SelfCheck(True, True, True)))
    f.step(sample(1, registered=True))

    def step(t, **kw):
        if external and t < 7:
            kw.setdefault("last_heartbeat_s", None)
        if not external and t > 6:
            t = 6 + (t - 6) / 2   # 정전에서는 막힘 뒤 버틴 시간(4 s 예산) 안에서 같은 순서를 본다
        return f.step(sample(t, external_power=external, **kw))

    assert step(3, stopped=False).action == "hold"
    assert step(4).action == "descend"
    stopped = step(6, gap_violation=True, stopped=False, button=button)
    assert stopped.action == "hold" and stopped.warning_sound
    assert step(7, gap_recovered=True, stopped=button, button=button).action == "hold"
    if not external and not button:
        # 정전에서 정지 입력 없이 막힘만 풀리면 1 s 비어 있고 정지가 확인된 관측에서 손바닥 없이 이어 내려간다
        assert step(8, stopped=True).action == "descend"
        return
    assert step(8, stopped=True, button=False, palm=True).action == "hold"
    assert step(9).action == "hold"
    c = step(10, palm=True)
    assert (c.action, c.power, c.remaining_s) == (
        "descend", "external" if external else "reserve", None if external else D - 2,
    )
    if not external:
        assert step(11, at_rest=True, stopped=False).action == "hold"
        assert step(12 - 2*PRE, at_rest=True).action == "hold"
        assert step(12 - PRE, **CONTACT).action == "short"
        assert step(12, **SAFE).action == "power_off"


def test_obstacle_stop_survives_switch_from_pc_loss_to_outage(sample):
    # R-08: 물건 제거 후 새 승인을 받는다.
    f = Fsm()
    f.step(sample(-1, checks=SelfCheck(True, True, True)))
    f.state = "S3"
    assert f.step(sample(0, last_heartbeat_s=None, gap_violation=True)).warning_sound
    assert f.step(sample(1, external_power=False)).action == "hold"
    assert f.step(sample(2, external_power=False, gap_recovered=True)).action == "hold"
    c = f.step(sample(3, external_power=False, palm=True))
    assert (c.action, c.remaining_s) == ("descend", D)


def test_outage_during_safe_mode_and_loss_of_both_supplies(arm, sample):
    arm.step(sample(0, last_heartbeat_s=None))
    assert arm.step(sample(1, last_heartbeat_s=None)).power == "external"
    c = arm.step(sample(2, external_power=False))
    assert (c.action, c.power) == ("hold", "reserve")
    c = arm.step(sample(3, external_power=False, reserve_power=False))
    assert (c.action, c.power) == ("unpowered", "none")
    assert c.message and c.rest_deg is None


@pytest.mark.parametrize("item,person,bad", [
    (0.040, 0.050, False), (0.0399, 0.050, True), (0.040, 0.0499, True),
])
def test_distance_boundaries(item, person, bad):
    c = Clearances(item, person)
    assert gap_violation(c, c, 0.002) is bad


def test_predict_approaching_person():
    assert gap_violation(Clearances(1, 0.3), Clearances(1, 0.35), 0.1)
    assert not gap_violation(Clearances(1, 0.3), Clearances(1, 0.25), 0.1)


def test_early_detection_keeps_person_gap():
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_paths.py")], capture_output=True, text=True, check=True).stdout
    assert out.count("헛정지 없음") == 1
    assert "정지 1.0 s에서 선 뒤 최소 R-10: 50.0 mm" in out


def test_outage_cuts_on_arrival_without_waiting_for_budget(sample):
    # R-19: 쉬는 자세 도착과 정지를 확인하면 남은 예산을 기다리지 않고 단락 제동 상태로 전원을 끈다.
    f = Fsm()
    f.state = "S3"
    f.step(sample(0, external_power=False))
    assert f.step(sample(1, external_power=False)).remaining_s == D
    assert f.step(sample(5, external_power=False, at_rest=False)).action == "descend"
    assert f.step(sample(6, external_power=False, at_rest=True, stopped=False)).action == "hold"
    assert f.step(sample(7, external_power=False, at_rest=True)).action == "hold"   # 받침 지지·단락 전환 미확인
    assert f.step(sample(8 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(8 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(8, external_power=False, **SAFE))
    assert c.action == "power_off" and not c.warning_sound


def test_outage_budget_expires_before_arrival_warns(sample):
    # R-19: 예산 안에 도착하지 못하면 버티며 경고한다(잔여 위험, D08).
    f = Fsm()
    f.state = "S3"
    f.step(sample(0, external_power=False))
    f.step(sample(1, external_power=False))
    c = f.step(sample(D + 1, external_power=False))
    assert c.action == "hold" and c.warning_sound and c.message == "휴식 자세 도착 미확인"


def test_outage_during_button_stop_keeps_holding(sample):
    f = Fsm()
    f.state = "S3"
    for t in (0, 1, 3):   # 버틸 수 있는 시간(4 s) 안
        c = f.step(sample(t, external_power=False, button=True))
        assert (c.power, c.action) == ("reserve", "hold")
    assert f.step(sample(3.5, external_power=False)).action == "hold"
    assert f.step(sample(3.9, external_power=False, palm=True)).remaining_s == D


def test_blocked_at_outage_onset_warns_immediately(sample):
    f = Fsm()
    f.state = "S3"
    c = f.step(sample(0, external_power=False, gap_violation=True))
    assert c.action == "hold" and c.power == "reserve" and c.warning_sound and c.message


def test_still_moving_at_rest_does_not_cut(sample):
    f = Fsm()
    f.state = "S3"
    f.step(sample(0, external_power=False))
    f.step(sample(1, external_power=False))
    c = f.step(sample(D + 1, at_rest=True, stopped=False, external_power=False))
    assert c.action == "hold" and c.power == "reserve"
    assert f.step(sample(D + 2 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(D + 2 - PRE, external_power=False, **CONTACT)).action == "short"
    assert f.step(sample(D + 2, external_power=False, **SAFE)).action == "power_off"


def _outage_descending(sample):
    f = Fsm()
    f.state = "S3"
    f.step(sample(0, external_power=False))
    assert f.step(sample(1, external_power=False)).action == "descend"
    return f


@pytest.mark.parametrize("t,late", [(1 + D - 0.1, False), (1 + D, False), (1 + D + 0.1, True)])
def test_first_arrival_around_deadline_is_recorded(sample, t, late):
    # R-19: 기한 직전·정각 도착은 정상 차단, 직후 첫 도착은 차단하면서 지연을 경고한다.
    f = _outage_descending(sample)
    assert f.step(sample(t - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(t - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(t, external_power=False, **SAFE))
    assert c.action == "power_off"
    assert c.warning_sound is late
    assert (c.message == "복귀 확인 지연") is late


@pytest.mark.parametrize("missing", ["rest_supported", "brake_shorted", "stopped"])
def test_no_cut_without_support_and_short_confirmation(sample, missing):
    # R-19: 받침 무전원 지지·단락 전환·정지 중 하나라도 미확인이면 차단하지 않고 버틴다. 기한이 지나면 경고한다.
    f = _outage_descending(sample)
    kw = {**SAFE, "stopped": True, missing: False}
    # 단락 응답만 빠지면 접촉 상승 관측에서 단락 명령이 나가고, 응답이 없으면 버틴다
    f.step(sample(4.9, external_power=False, at_rest=True))
    assert f.step(sample(5, external_power=False, **kw)).action == ("short" if missing == "brake_shorted" else "hold")
    c = f.step(sample(1 + D + 1, external_power=False, **kw))
    assert c.action == ("hold" if missing == "brake_shorted" else "short_brake") and c.warning_sound and c.message


def test_deadline_keeps_running_while_waiting_at_rest(sample):
    # 도착 뒤 확인을 기다린 시간도 기한에서 뺀다. 도착 신호가 사라지면 남은 기한으로 하강한다.
    f = _outage_descending(sample)
    f.step(sample(6, external_power=False, at_rest=True, stopped=False))
    assert f.step(sample(8, external_power=False)).remaining_s == D-7
    f.step(sample(9, external_power=False, at_rest=True, stopped=False))
    f.step(sample(20, external_power=False, at_rest=True, stopped=False))
    c = f.step(sample(21, external_power=False))
    assert c.action == "short_brake"


def test_cut_is_final(sample):
    f = _outage_descending(sample)
    assert f.step(sample(5 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(5 - PRE, external_power=False, **CONTACT)).action == "short"
    assert f.step(sample(5, external_power=False, **SAFE)).action == "power_off"
    assert f.step(sample(6, external_power=False, palm=True)).action == "power_off"
    assert f.step(sample(7, external_power=False, reserve_power=False)).action == "power_off"


def test_conflicting_signals_never_restart_descent(sample):
    # 단락 전환이 참으로 보고된 뒤 도착 신호만 사라져도 다시 내려가지 않고 버티며 경고한다.
    f = _outage_descending(sample)
    assert f.step(sample(4, external_power=False, at_rest=True, brake_shorted=True)).action == "hold"
    c = f.step(sample(5, external_power=False, brake_shorted=True))
    assert c.action == "hold" and c.warning_sound and c.message == "복귀 신호 불일치"
    c = f.step(sample(6, external_power=False))   # 모든 신호가 거짓(미확인)이어도 자동으로 풀지 않는다
    assert c.action == "hold" and c.message == "복귀 신호 불일치"


def test_support_or_short_without_arrival_blocks_descent(sample):
    f = _outage_descending(sample)
    c = f.step(sample(2, external_power=False, rest_supported=True, brake_shorted=True))
    assert c.action == "hold" and c.warning_sound and c.message == "복귀 신호 불일치"


def test_first_stop_wait_is_watched(sample):
    # 정전 직후 정지 대기: 1 s 안에 정지가 없으면 경고, 늦은 정지 뒤 차단도 지연으로 알린다.
    f = Fsm()
    f.state = "S3"
    f.step(sample(0, external_power=False, stopped=False))
    assert not f.step(sample(0.999, external_power=False, stopped=False)).warning_sound
    c = f.step(sample(1.0, external_power=False, stopped=False))
    assert c.action == "hold" and c.warning_sound and c.message == "정지 기한 초과"
    assert f.step(sample(35, external_power=False, stopped=False)).warning_sound
    assert f.step(sample(36 - PRE, external_power=False, **CONTACT)).action == "short_brake"
    c = f.step(sample(36, external_power=False, **SAFE))
    assert c.action == "short_brake" and c.warning_sound


@pytest.mark.parametrize("arrive_tick,late", [(16001, False), (16002, True)])
def test_deadline_exact_with_2ms_ticks(sample, arrive_tick, late):
    # 2 ms 걸음으로 하강을 시작해 정확히 15,000걸음(30 s)째 도착은 기한 안이다(부동소수 누적 오차 무시).
    f = Fsm()
    f.state = "S3"
    f.step(sample(1000 * 0.002, external_power=False, stopped=False))
    assert f.step(sample(1001 * 0.002, external_power=False)).action == "descend"
    for k in range(1002, arrive_tick-1):
        assert f.step(sample(k * 0.002, external_power=False)).action in ("descend", "hold")
    assert f.step(sample(arrive_tick * 0.002 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(arrive_tick * 0.002 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(arrive_tick * 0.002, external_power=False, **SAFE))
    assert c.action == "power_off" and c.warning_sound is late


def test_missing_confirmations_are_named(sample):
    f = _outage_descending(sample)
    c = f.step(sample(1 + D + 1, external_power=False, at_rest=True, stopped=False, rest_supported=True))
    assert c.action == "hold" and c.warning_sound
    assert "정지" in c.message and "단락" in c.message and "받침" not in c.message


def _outage_from_s3():
    f = Fsm()
    f.state = "S3"
    return f


def test_signal_history_kept_from_outage_entry(sample):
    # 정전 첫 관측에서 단락이 보고되면 정지 뒤에도 내려가지 않는다.
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False, brake_shorted=True))
    c = f.step(sample(0.002, external_power=False))
    assert c.action == "hold" and c.message == "복귀 신호 불일치"


def test_signal_history_kept_during_stop_wait(sample):
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    f.step(sample(0.002, external_power=False, stopped=False, rest_supported=True))
    c = f.step(sample(0.004, external_power=False))
    assert c.action == "hold" and c.message == "복귀 신호 불일치"


def test_signal_history_kept_while_blocked(sample):
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    assert f.step(sample(0.002, external_power=False)).action == "descend"
    f.step(sample(0.004, external_power=False, encoder_fault=True, brake_shorted=True))
    c = f.step(sample(0.006, external_power=False))
    assert c.action == "hold" and c.message == "복귀 신호 불일치"


def test_signal_history_kept_while_waiting_reapproval(sample):
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    assert f.step(sample(0.002, external_power=False)).action == "descend"
    f.step(sample(1, external_power=False, gap_violation=True))
    f.step(sample(2, external_power=False, gap_recovered=True, at_rest=True, brake_shorted=True))
    c = f.step(sample(3, external_power=False, palm=True))
    assert c.action == "hold" and c.message == "복귀 신호 불일치"


def test_first_stop_after_deadline_is_late(sample):
    # 1 s를 넘겨 처음 정지가 확인되면 그 관측에서 경고하고, 차단 때 지연으로 알린다.
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    assert not f.step(sample(0.998, external_power=False, stopped=False)).warning_sound
    c = f.step(sample(1.002, external_power=False))
    assert c.action == "descend" and c.warning_sound and c.message == "정지 기한 초과"
    assert f.step(sample(3 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(3 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(3, external_power=False, **SAFE))
    assert c.action == "power_off" and c.warning_sound and c.message == "복귀 확인 지연"


def test_first_stop_deadline_with_2ms_ticks(sample):
    # 205번째 걸음 정전, 705번째(정확히 1 s)까지 미정지, 706번째 네 조건 참.
    f = _outage_from_s3()
    f.step(sample(205 * 0.002, external_power=False, stopped=False))
    for k in range(206, 705):
        assert not f.step(sample(k * 0.002, external_power=False, stopped=False)).warning_sound
    c = f.step(sample(705 * 0.002, external_power=False, stopped=False))
    assert c.warning_sound and c.message == "정지 기한 초과"
    assert f.step(sample(708 * 0.002 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(708 * 0.002 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(708 * 0.002, external_power=False, **SAFE))
    assert c.action == "power_off" and c.warning_sound and c.message == "복귀 확인 지연"


def test_slow_reapproval_is_not_a_late_stop(sample):
    # 막힘 뒤 제때 정지하고 재승인만 늦은 경우는 정지 지연으로 경고하지 않는다.
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    assert f.step(sample(0.5, external_power=False)).action == "descend"
    f.step(sample(1, external_power=False, gap_violation=True))
    f.step(sample(1.5, external_power=False, gap_recovered=True))
    c = f.step(sample(4.4, external_power=False, palm=True))   # 막힘부터 버틴 시간이 4.0 s에 닿기 전(닿으면 제동이 먼저)
    assert c.action == "descend" and not c.warning_sound
    assert f.step(sample(6 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(6 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(6, external_power=False, **SAFE))
    assert c.action == "power_off" and not c.warning_sound


def test_late_first_stop_warns_while_waiting_pad_confirmation(sample):
    # 늦은 첫 정지가 도착과 같은 관측이면 받침 확인 대기 중에도 바로 경고한다.
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    f.step(sample(0.998, external_power=False, stopped=False))
    c = f.step(sample(1.002, external_power=False, at_rest=True))
    assert c.action == "hold" and c.warning_sound and c.message == "정지 기한 초과"
    assert f.step(sample(3 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(3 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(3, external_power=False, **SAFE))
    assert c.action == "power_off" and c.warning_sound and c.message == "복귀 확인 지연"


def test_late_first_stop_warns_while_waiting_reapproval(sample):
    # 막힘 뒤 늦은 첫 정지가 재승인 대기와 겹쳐도 바로 경고한다.
    f = _outage_from_s3()
    f.step(sample(0, external_power=False, stopped=False))
    assert f.step(sample(0.002, external_power=False)).action == "descend"
    f.step(sample(1, external_power=False, gap_violation=True))
    f.step(sample(1.998, external_power=False, stopped=False))
    c = f.step(sample(2.002, external_power=False, gap_recovered=True))
    # 정전에서는 1 s 비어 있으면 손바닥 없이 이어 내려가고, 늦은 첫 정지는 그 관측에서 경고한다
    assert c.action == "descend" and c.warning_sound and c.message == "정지 기한 초과"
    assert f.step(sample(3, external_power=False, palm=True)).action == "descend"
    assert f.step(sample(4 - 2*PRE, external_power=False, at_rest=True)).action == "hold"
    assert f.step(sample(4 - PRE, external_power=False, **CONTACT)).action == "short"
    c = f.step(sample(4, external_power=False, **SAFE))
    assert c.action == "power_off" and c.warning_sound and c.message == "복귀 확인 지연"
