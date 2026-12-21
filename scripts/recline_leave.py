"""기대기에서 떠나는 확정 순서(2026-12-11 승인). 값은 models/exterior_v4/overrides.json의 recline_leave 한 곳.

기댄 채 손바닥 → 화면이 먼저 후퇴 자세로(2.0 s) → 사람이 일어남 → 다시 손바닥 → 후퇴 자세에서 목표로(4.0 s).
들어오는 길(→기대기)과 다른 전환은 transition_via_rad 그대로다.
"""
import json
from pathlib import Path

import numpy as np

OVERRIDES = Path(__file__).resolve().parents[1] / "models/exterior_v4/overrides.json"
L = json.loads(OVERRIDES.read_text())["recline_leave"]
Q = np.array(L["retreat_q_rad"])
MOVE_S = L["retreat_move_s"]
TO = ("sit", "lean", "head_forward", "stand")


def legs(pose):
    """pose = {자세 이름: 관절값}. 승인 순서의 팔 이동 5개."""
    pts = lambda a, b: [np.array(a, float), np.array(b, float)]
    return {"recline>retreat": pts(pose["recline"], Q), **{f"retreat>{b}": pts(Q, pose[b]) for b in TO}}
