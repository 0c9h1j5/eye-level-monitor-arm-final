import pytest

from eye_level_arm.control.install import ready
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, PostureEvents, SelfCheck


@pytest.mark.parametrize("field", ["drives_ok", "reserve_ok", "rest_contact"])
def test_failed_self_check_blocks_startup(sample, field):
    checks = dict(drives_ok=True, reserve_ok=True, rest_contact=True)
    checks[field] = False
    check = SelfCheck(**checks)
    assert not ready(check)
    cmd = Fsm().step(sample(0, checks=check, palm=True))
    assert (cmd.state, cmd.action) == ("S0", "hold")
    assert cmd.message


def test_startup_requires_checks_and_new_approval(sample):
    f = Fsm()
    assert f.step(sample(0, palm=True)).state == "S0"
    c = f.step(sample(1, checks=SelfCheck(True, True, True), palm=True))
    assert (c.state, c.action) == ("S1", "hold")
    assert f.step(sample(2, registered=True)).state == "S2"
    assert f.step(sample(3, palm=True)).action == "plan"


def test_registration_precedes_first_proposal_and_approval(sample):
    # R-16: 전원·USB 연결, 자기 점검, 기본 자세 등록, 첫 손바닥 승인을 거친다.
    f = Fsm()
    assert f.step(sample(0, registered=True)).state == "S0"  # 점검 전 등록
    assert f.step(sample(1, checks=SelfCheck(True, True, True))).state == "S1"
    changed = PostureEvents(True, False, False, False)
    c = f.step(sample(2, events=changed))
    assert (c.state, c.action) == ("S1", "hold")
    assert f.step(sample(3, palm=True, at_recline=True)).action == "hold"
    plan = MovePlan("ok", (0.0,) * 6, q_from=(0.0,) * 6)
    assert f.step(sample(4, plan=plan, palm=True)).action == "hold"
    cmd = f.step(sample(5, registered=True, palm=True))
    assert (cmd.state, cmd.action) == ("S2", "hold")
    assert f.step(sample(6, plan=plan)).action == "hold"
    assert f.step(sample(7, palm=True)).action == "plan"
    assert f.step(sample(8, plan=plan)).action == "move"


def test_missing_pc_cannot_bypass_initial_checks(sample):
    f = Fsm()
    for t in (0, 1, 9):
        c = f.step(sample(t, last_heartbeat_s=None, at_rest=True))
        assert (c.state, c.action) == ("S0", "hold")
    assert f.step(sample(10, palm=True)).state == "S0"


def test_stop_before_startup_does_not_skip_checks(sample):
    f = Fsm()
    assert f.step(sample(0, button=True)).state == "S9"
    assert f.step(sample(1, palm=True)).state == "S9"  # 해제와 같은 관측의 손바닥은 받지 않는다(R-12)
    assert f.step(sample(2, palm=True)).state == "S0"
