"""정전 복귀 순서 고르기(D06-4, D08 H-03, 명세 safety_return_route).

순서마다의 사람 거리·충돌·연동·시간은 계산 함수(evaluate)가 준다. 그 계산은 최종 외형 메시와 사람 모형 사이 거리를
0.02 s 간격으로 재야 해서 실시간으로 돌리지 않는다(미리 계산한 표로 채울 남은 일). 이 모듈은 고르는 규칙만 둔다.
"""
from __future__ import annotations

import math
from collections.abc import Mapping

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import ReturnCheck

CONFIG = load_config()
SEQUENCE = tuple(CONFIG["return_order"]["sequence"])
POSTURES = tuple(CONFIG["return_order"]["postures"])
PERSON_GAP_M = CONFIG["safety"]["person_gap_m"]
DEADLINE_S = CONFIG["power"]["descent_s"]
PAD_HOLD_S = CONFIG["power"]["pad_hold_s"]


def _real(v) -> bool:
    """유한한 실수(불리언·문자열 제외)."""
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _zero_count(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool) and v == 0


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
    """정해진 차례로 계산을 맡겨 처음 통과한 순서 이름을 준다. 없으면 None(명세 2·3)."""
    for order in sequence:
        try:
            if order_ok(evaluate(order)):
                return order
        except Exception:  # noqa: BLE001 — 계산하지 못한 순서·잘못된 결과는 그 순서의 실패로 보고 다음 순서를 본다
            continue
    return None


def has_return(evaluate, sequence=SEQUENCE) -> bool:
    return select_order(evaluate, sequence) is not None
