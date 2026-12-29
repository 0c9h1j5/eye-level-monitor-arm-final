"""기동·정전·잔여 이동 중 한 관측만 들어오는 신호."""
from functools import cache
import math
import random

import pytest

from eye_level_arm.control import motion
from eye_level_arm.decision import fsm
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import SelfCheck
from test_fist import signal
from test_follow import following, OK


def wrist(overload):
    return tuple(map(math.radians, (0, 1, 0, 44.30 if overload else 44.29, 60, 0)))


@pytest.mark.parametrize("key", ["rest_supported", "brake_shorted"])
def test_outage_overload_pulse(key):
    f = Fsm()
    for i in range(5):
        c = f.step(signal(.002*i, external_power=False, q_now=wrist(i < 2), **{key: i == 1}))
        assert c.action == "hold" and c.warning_sound
    assert "불일치" in c.message


def test_startup_disconnect():
    f = Fsm()
    f.step(signal(0, encoder_fault=True))
    f.step(signal(1, link_ok=False))
    for i in range(2, 6):
        c = f.step(signal(i, checks=SelfCheck(True, True, True), registered=True, palm=i==4, plan=OK))
        assert c.state in ("S0", "S8") and c.action == "hold"
    assert f.step(signal(6, confirm=True, palm=True)).state == "S0"
    assert f.step(signal(7, checks=SelfCheck(True, True, True))).state == "S1"


def test_random_pulses(monkeypatch):
    # 같은 관절각에서 같은 복귀 경로를 검사한다. 이 시험 안에서만 역동역학 모델을
    # 재사용하고 양 끝 각·모델 함수·속도·표본 수·하강 여부가 같은 구간의 최댓값을 보관한다.
    # 판단 이력과 정지 신호는 매번 새 상태 기계에서 처리한다.
    monkeypatch.setattr(fsm, "StopTorqueModel", cache(fsm.StopTorqueModel))
    monkeypatch.setattr(motion, "stop_ratio_along", cache(motion.stop_ratio_along))

    isolated = random.Random(325)
    # 다른 정지 원인이 부족 신호 누락을 가리지 않도록 단독 입력도 반복한다.
    for trial in range(100):
        f = following()
        pulse = isolated.randrange(8)
        for i in range(8):
            sample = signal(7 + i*.002, reserve_ok=i != pulse, stopped=False)
            sample.finishing = True
            c = f.step(sample)
            if i == pulse:
                assert c.warning_sound and "전원" in c.message, (trial, pulse)
        assert f.step(signal(8, posture_moving=True, move_toward_person=False)).action not in ("plan", "move")

    rng = random.Random(325)
    for trial in range(500):
        f = Fsm()
        seen = stopped = False
        for i in range(12):
            contact, response, halt, heavy = (rng.random() < prob for prob in (.1, .1, .35, .45))
            seen |= contact or response
            if i and halt:
                stopped = True
            c = f.step(signal(.002*i, external_power=False, q_now=wrist(heavy), stopped=halt,
                              rest_supported=contact, brake_shorted=response))
            if c.action == "descend":
                assert stopped and not seen, (trial, i)
            if heavy:
                stopped = False
        f = following()
        locked = False
        for i in range(8):
            fault = rng.choice(["", "", "button", "fist", "absent", "encoder_fault", "gap_violation", "low"])
            kw = {fault: True} if fault not in ("", "low") else {}
            locked |= bool(fault)
            sample = signal(7+i*.002, reserve_ok=fault != "low", stopped=bool(rng.getrandbits(1)), **kw)
            sample.finishing = True
            c = f.step(sample)
            assert not locked or c.action not in ("plan", "move"), (trial, i)
        c = f.step(signal(8, posture_moving=True, move_toward_person=False))
        assert not locked or c.action not in ("plan", "move"), trial
        f = Fsm()
        for i in range(10):
            c = f.step(signal(i, encoder_fault=i==0, link_ok=rng.random()>.3, checks=SelfCheck(True,True,True),
                              registered=True, palm=bool(rng.getrandbits(1)), plan=OK))
            assert c.action not in ("plan", "move", "retreat") and c.state in ("S0","S8")
        f = following()
        for i in range(rng.randrange(1, 10)):
            f.step(signal(7+i*.002))
        assert f.step(signal(8, posture_moving=True, move_toward_person=False)).action == "plan"
        assert f.step(signal(9, plan=OK)).action == "move"
