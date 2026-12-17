import pytest

from eye_level_arm.control.install import ready
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import SelfCheck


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
