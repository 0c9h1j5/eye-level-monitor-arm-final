"""전원: Mean Well GST220A24-R7B 221 W(2026-12-15 결정). 최악 167.52 W(브레이크 11.5 W × 2 포함) = 75.8%. 구동기 효율·동시 피크는 확인 전."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "scripts"))
import check_hold as h  # noqa: E402
import check_torque as ct  # noqa: E402


def test_worst_case_power_with_two_brakes():
    watts = sum(ct.power_estimate(ct.analyze(h.MODEL))) + 2 * ct.BRAKE_W
    assert ct.PSU_W == 221.0 and ct.BRAKE_W == 11.5
    assert watts == pytest.approx(167.52, abs=0.01)
    assert watts / ct.PSU_W == pytest.approx(0.758, abs=0.001)
