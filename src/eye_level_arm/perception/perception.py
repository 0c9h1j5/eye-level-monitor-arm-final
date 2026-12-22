"""장면 값을 읽어 사람 상태와 입력값을 만든다(10 Hz). D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np

    from eye_level_arm.interfaces import PersonState


def read_person(model, data, inputs) -> PersonState:
    """장면, 시험 입력(손바닥·정지 입력) → 사람 상태

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        inputs: 시험 대본의 입력값(손바닥, 정지 입력(PC 정지 단축키·화면 정지), 확인, 물건 치움).

    Returns:
        사람 상태.

    단위: m, s. 근거: D06 인터페이스 ①②.
    """
    raise NotImplementedError
