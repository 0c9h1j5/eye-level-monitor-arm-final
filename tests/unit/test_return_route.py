"""정전 복귀 순서 고르기(명세 safety_return_route). 순서마다의 거리·충돌·연동·시간은 계산 함수가 준다고 보고 규칙만 본다."""
import math

import pytest

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import ReturnCheck
from eye_level_arm.safety.return_route import has_return, order_ok, select_order

CFG = load_config()
SEQ = CFG["return_order"]["sequence"]
GAP = CFG["safety"]["person_gap_m"]
LIMIT = CFG["power"]["descent_s"]


def check(sit=0.1, recline=0.1, stand=0.1, collisions=0, interlock=0, duration=20.0):
    return ReturnCheck(person_min_m={"sit": sit, "recline": recline, "stand": stand}, collisions=collisions,
                       interlock_violations=interlock, duration_s=duration)


def test_sequence_and_postures_come_from_config():
    assert SEQ[0] == "O1" and len(SEQ) == len(set(SEQ))
    assert CFG["return_order"]["postures"] == ["sit", "recline", "stand"]


@pytest.mark.parametrize("kw,ok", [
    ({}, True),
    (dict(stand=GAP - 0.0001), False),          # 서 있는 사람만 미달해도 통과가 아니다
    (dict(recline=GAP - 0.0001), False),
    (dict(sit=GAP), True),                       # 50 mm 정각은 통과
    (dict(collisions=1), False),
    (dict(interlock=1), False),
    (dict(duration=LIMIT), True),
    (dict(duration=LIMIT + 0.01), False),
    (dict(stand=math.nan), False),
])
def test_order_needs_all_three_postures_and_every_condition(kw, ok):
    assert order_ok(check(**kw)) is ok


def test_missing_posture_is_not_a_pass():
    c = ReturnCheck(person_min_m={"sit": 0.1, "recline": 0.1}, collisions=0, interlock_violations=0, duration_s=10.0)
    assert not order_ok(c)


def test_first_passing_order_in_sequence_is_used_and_later_orders_are_not_computed():
    asked = []
    results = {SEQ[0]: check(stand=0.03), SEQ[1]: check(), SEQ[2]: check()}

    def evaluate(order):
        asked.append(order)
        return results.get(order)
    assert select_order(evaluate) == SEQ[1]
    assert asked == SEQ[:2]


def test_none_when_no_order_passes_and_errors_count_as_fail():
    def evaluate(order):
        if order == SEQ[0]:
            raise RuntimeError("계산 실패")
        return None if order == SEQ[1] else check(stand=0.02)
    assert select_order(evaluate) is None
    assert has_return(evaluate) is False
    assert has_return(lambda order: check()) is True
