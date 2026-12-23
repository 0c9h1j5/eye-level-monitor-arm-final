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


PAD_HOLD = CFG["power"]["pad_hold_s"]


@pytest.mark.parametrize("bad", [
    dict(duration=-1.0), dict(duration=0.0), dict(duration=PAD_HOLD - 0.01), dict(duration=True),
    dict(stand=True), dict(sit=False), dict(collisions=True), dict(interlock=False), dict(collisions=-1),
    dict(collisions=0.5), dict(duration="20"), dict(stand="0.1"),
])
def test_impossible_or_mistyped_results_are_not_a_pass(bad):
    assert not order_ok(check(**bad))


@pytest.mark.parametrize("junk", [{}, [], "O1", 1, ReturnCheck(person_min_m=[0.1, 0.1, 0.1], collisions=0,
                                                              interlock_violations=0, duration_s=20.0)])
def test_mistyped_result_fails_that_order_and_the_next_order_is_still_tried(junk):
    results = {SEQ[0]: junk, SEQ[1]: check()}
    assert order_ok(junk) is False
    assert select_order(lambda order: results.get(order)) == SEQ[1]


def test_o5_turning_j1_is_not_a_candidate():
    # J1은 돌아간 채 내려온다(D03). J1을 0°로 돌리는 순서는 후보에 두지 않는다
    assert "O5" not in SEQ


import numpy as np  # noqa: E402


@pytest.mark.parametrize("kw", [
    dict(stand=np.float32(0.06)), dict(stand=np.float16(0.06)), dict(sit=np.longdouble(0.06)),
    dict(duration=np.float32(20)), dict(duration=np.int32(20)), dict(collisions=np.int64(0)),
    dict(interlock=np.int32(0)), dict(collisions=np.uint64(0)),
])
def test_valid_numpy_numbers_are_accepted(kw):
    # NumPy로 센 위반 수(np.sum → np.int64)나 float32 거리도 같은 값이면 통과다
    assert order_ok(check(**kw))


@pytest.mark.parametrize("kw", [
    dict(stand=np.bool_(True)), dict(duration=np.bool_(True)), dict(collisions=np.bool_(False)),
    dict(stand=np.float32("nan")), dict(duration=np.float64("inf")), dict(stand=np.array([0.1])),
    dict(collisions=np.array(0)), dict(duration=np.timedelta64(20, "s")), dict(collisions=np.float64(0.0)),
])
def test_numpy_bools_nonfinite_arrays_and_timedeltas_are_rejected(kw):
    assert not order_ok(check(**kw))


def test_extra_sequence_cannot_approve_an_order_outside_the_configured_candidates():
    # O5에만 정상 결과가 있다. 호출자가 목록에 O5를 넣어도 설정 후보 밖이라 통과가 아니다
    def evaluate(order):
        return check() if order == "O5" else None
    assert select_order(evaluate) is None
    assert select_order(evaluate, (*SEQ, "O5")) is None
    assert has_return(evaluate, ("O5",)) is False
    assert select_order(lambda o: check(), (SEQ[2], SEQ[0])) == SEQ[2]    # 허용한 후보 안에서는 차례를 바꿀 수 있다
