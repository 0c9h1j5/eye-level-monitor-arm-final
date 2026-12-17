"""역기구학. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np


def solve(model, data, position, rotation, q0) -> np.ndarray | None:
    """화면 목표, 시작 관절각 → 관절각 6개 또는 해 없음

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        position: 화면 가운데 목표 위치(m).
        rotation: 화면 목표 회전행렬 3×3.
        q0: 역기구학 시작 관절각 6개(rad).

    Returns:
        관절각 6개 또는 해 없음.

    단위: m → rad. 근거: D06-3.
    """
    raise NotImplementedError
