import math

from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import SelfCheck
from test_fsm_recline import obs


def test_overload_on_outage_entry():
    f = Fsm()
    for t, j4 in [(0, 44.30), (.002, 44.29), (1.002, 44.29)]:
        q = tuple(map(math.radians, (0, 1, 0, j4, 60, 0)))
        c = f.step(obs(t, external_power=False, stopped=False, q_now=q))
        assert c.action == "hold" and c.state == "outage"
    assert c.warning_sound and "기한" in c.message


def test_overload_before_self_check():
    f = Fsm()
    checks = SelfCheck(False, False, False)
    q = tuple(map(math.radians, (0, 0, 0, 48, 90, 0)))
    assert f.step(obs(0, q_now=q, checks=checks)).state == "S8"
    f.step(obs(1, stopped=True, checks=checks))
    assert f.step(obs(2, stopped=True, palm=True, checks=checks)).state == "S0"
    assert f.step(obs(3, registered=True, checks=checks)).state == "S0"
    assert f.step(obs(4, palm=True, checks=checks)).action == "hold"
    assert f.step(obs(5, checks=SelfCheck(True, True, True))).state == "S1"
