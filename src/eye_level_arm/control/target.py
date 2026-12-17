"""눈과 시선에서 화면 목표를 정한다. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np


def screen_target(eye, gaze, distance) -> tuple:
    """눈 위치, 시선 방향, 눈–화면 거리 → (화면 가운데 위치, 회전행렬 3×3)

    Args:
        eye: 눈 위치 x·y·z (m).
        gaze: 시선 방향 단위벡터.
        distance: 눈–화면 거리(m).

    Returns:
        (화면 가운데 위치, 회전행렬 3×3).

    단위: m. 근거: R-01, R-02, R-14, D03 ②.
    """
    raise NotImplementedError
