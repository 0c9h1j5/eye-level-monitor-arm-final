"""PC 프로그램: 팔이 보낸 문구를 팝업으로 띄우고 살아 있다는 신호를 보낸다. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np


def show_popup(kind, text) -> None:
    """종류(제안·알림·경고·설치), 문구 → 화면 팝업

    Args:
        kind: 문구 종류(제안·알림·경고·설치).
        text: 팝업 문구.

    단위: —. 근거: R-17, D06 ⑦⑩.
    """
    raise NotImplementedError


def heartbeat(t) -> dict:
    """시각 → 팔에 보낼 생존 신호

    Args:
        t: 시각 또는 경과 시간(s).

    Returns:
        팔에 보낼 생존 신호.

    단위: s. 근거: R-18, D06 ⑪.
    """
    raise NotImplementedError
