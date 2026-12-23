"""정전 복귀 순서 고르기(D06-4, D08 H-03, 명세 safety_return_route).

순서마다의 사람 거리·충돌·연동·시간은 계산 함수(evaluate)가 준다. 그 계산은 최종 외형 메시와 사람 모형 사이 거리를
0.02 s 간격으로 재야 해서 실시간으로 돌리지 않는다(미리 계산한 표로 채울 남은 일). 이 모듈은 고르는 규칙만 둔다.
"""
from __future__ import annotations

import math

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import ReturnCheck

CONFIG = load_config()
SEQUENCE = tuple(CONFIG["return_order"]["sequence"])
POSTURES = tuple(CONFIG["return_order"]["postures"])
PERSON_GAP_M = CONFIG["safety"]["person_gap_m"]
DEADLINE_S = CONFIG["power"]["descent_s"]


def order_ok(c: ReturnCheck) -> bool:
    """사람 세 자세 모두 50 mm 이상, 충돌 0, 연동 위반 0, 30 s 이하(명세 1)."""
    try:
        gaps = [float(c.person_min_m[p]) for p in POSTURES]
        duration = float(c.duration_s)
    except (KeyError, TypeError, ValueError):
        return False
    return (all(math.isfinite(g) and g >= PERSON_GAP_M for g in gaps) and c.collisions == 0
            and c.interlock_violations == 0 and math.isfinite(duration) and duration <= DEADLINE_S)


def select_order(evaluate, sequence=SEQUENCE):
    """정해진 차례로 계산을 맡겨 처음 통과한 순서 이름을 준다. 없으면 None(명세 2·3)."""
    for order in sequence:
        try:
            result = evaluate(order)
        except Exception:  # noqa: BLE001 — 계산하지 못한 순서는 통과가 아니다
            continue
        if result is not None and order_ok(result):
            return order
    return None


def has_return(evaluate, sequence=SEQUENCE) -> bool:
    return select_order(evaluate, sequence) is not None
