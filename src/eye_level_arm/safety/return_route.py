"""정전 복귀 순서 고르기(D06-4, D08 H-03, 명세 safety_return_route).

순서마다의 사람 거리·충돌·연동·시간은 계산 함수(evaluate)가 준다. 그 계산은 최종 외형 메시와 사람 모형 사이 거리를
0.02 s 간격으로 재야 해서 실시간으로 돌리지 않는다(미리 계산한 표로 채울 남은 일). 이 모듈은 고르는 규칙만 둔다.
"""
from __future__ import annotations

import math
import numbers
from collections.abc import Mapping

import numpy as np

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import ReturnCheck

CONFIG = load_config()
SEQUENCE = tuple(CONFIG["return_order"]["sequence"])
POSTURES = tuple(CONFIG["return_order"]["postures"])
PERSON_GAP_M = CONFIG["safety"]["person_gap_m"]
DEADLINE_S = CONFIG["power"]["descent_s"]
PAD_HOLD_S = CONFIG["power"]["pad_hold_s"]


_NOT_NUMBERS = (bool, np.bool_, np.timedelta64, np.datetime64)   # NumPy 시간 간격형은 정수형을 상속하므로 따로 뺀다


def _real(v) -> bool:
    """유한한 실수 스칼라(Python·NumPy 실수·정수). 불리언(NumPy 포함)·문자열·배열·시간 간격형·NaN·무한대는 아니다."""
    return (isinstance(v, numbers.Real) and not isinstance(v, _NOT_NUMBERS)
            and math.isfinite(float(v)))


def _zero_count(v) -> bool:
    """정수 0(Python·NumPy 정수). 불리언·실수 0.0은 아니다."""
    return isinstance(v, numbers.Integral) and not isinstance(v, _NOT_NUMBERS) and int(v) == 0


def order_ok(c) -> bool:
    """사람 세 자세 모두 50 mm 이상, 충돌 0, 연동 위반 0, 받침 유지 시간 이상 30 s 이하(명세 1).
    자료형이 틀리거나(불리언·문자열·사전이 아닌 거리) 물리적으로 불가능한 시간(음수·0·받침 유지보다 짧음)이면 통과가 아니다."""
    if not isinstance(c, ReturnCheck) or not isinstance(c.person_min_m, Mapping):
        return False
    gaps = [c.person_min_m.get(p) for p in POSTURES]
    if not all(_real(g) and g >= PERSON_GAP_M for g in gaps):
        return False
    if not (_zero_count(c.collisions) and _zero_count(c.interlock_violations)):
        return False
    return _real(c.duration_s) and PAD_HOLD_S <= c.duration_s <= DEADLINE_S


def select_order(evaluate, sequence=SEQUENCE):
    """정해진 차례로 계산을 맡겨 처음 통과한 순서 이름을 준다. 없으면 None(명세 2·3).
    sequence로 차례를 바꾸거나 일부만 고를 수 있지만, 설정의 후보(SEQUENCE)에 없는 순서는 계산하지 않고 통과로 보지 않는다."""
    for order in sequence:
        if order not in SEQUENCE:
            continue
        try:
            if order_ok(evaluate(order)):
                return order
        except Exception:  # noqa: BLE001 — 계산하지 못한 순서·잘못된 결과는 그 순서의 실패로 보고 다음 순서를 본다
            continue
    return None


def has_return(evaluate, sequence=SEQUENCE) -> bool:
    return select_order(evaluate, sequence) is not None
