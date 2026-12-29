"""평가용 단순 형상과 D03 경계. 장면·제어에는 넣지 않는다."""
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from eval_gap import Clearances, gap_violation, nearest, rim_gap


@pytest.mark.parametrize("shape,size,x,expected", [
    ("sphere", ".05", .20, .05),
    ("box", ".05 .01 .01", .19, .04),
    ("cylinder", ".05 .04", .19, .04),
    ("capsule", ".05 .04", .14, -.01),
    ("sphere", ".05", .15, 0.),
])
def test_known_gap(shape, size, x, expected):
    m = mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
        <geom type="box" size=".1 .1 .1"/>
        <geom type="{shape}" size="{size}" pos="{x} 0 0"/>
        </worldbody></mujoco>""")
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    assert nearest(m, d, [0], [1])[0] == pytest.approx(expected, abs=1e-6)


def test_rim_and_thresholds():
    assert rim_gap(np.array([0., -.155, .203]), .095) == pytest.approx(.005)
    assert rim_gap(np.array([0., -.055, 0.]), .095) == pytest.approx(.087)
    edge = Clearances(.04, .05)
    assert not gap_violation(edge, edge, .1)
    assert gap_violation(edge, Clearances(.06, .05), .1)
    for gap in (Clearances(.039, .05), Clearances(.04, .049)):
        assert gap_violation(gap, gap, .1)
