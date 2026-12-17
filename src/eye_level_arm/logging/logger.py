"""이벤트와 시험 결과를 남긴다. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np


def log_event(path, t, event) -> None:
    """시각, 이벤트 → JSON 한 줄

    Args:
        path: 쓸 파일 경로.
        t: 시각 또는 경과 시간(s).
        event: 이벤트 내용(dict).

    단위: s. 근거: D06-5(상태가 바뀔 때).
    """
    raise NotImplementedError


def write_result(path, row) -> None:
    """시험 값 → logs/results.csv 한 줄

    Args:
        path: 쓸 파일 경로.
        row: 시험 값(dict, D06 인터페이스 ⑧).

    단위: m, mm, s. 근거: R-07, D06 ⑧.
    """
    raise NotImplementedError
