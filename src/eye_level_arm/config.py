"""설정값 로더. 숫자는 config/arm.toml에 두고 코드는 여기서 읽는다.

설계 숫자의 출처는 docs/D06_architecture.md, docs/D06-3_mechanism.md, docs/D08_risk.md다.
지금은 로더만 두고, 각 모듈이 상수 대신 이 값을 읽게 잇는 것은 11일차 통합 때 한다.
"""
from __future__ import annotations

import tomllib
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "config" / "arm.toml"


def load_config(path=None) -> dict:
    """config/arm.toml을 읽어 dict로 돌려준다. path를 주면 그 파일을 읽는다."""
    with open(path or DEFAULT_CONFIG, "rb") as f:
        return tomllib.load(f)
