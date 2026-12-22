"""화면 아래 거리 센서 값이 없으면 움직이지 않는다(D08 H-02, R-08)."""
import math

import pytest

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import Clearances
from eye_level_arm.safety.safety import gap_violation, tof_nearest

SAFETY = load_config()["safety"]


def test_two_sensors_expected():
    assert SAFETY["tof_count"] == 2


def test_nearest_of_two_sensors():
    assert tof_nearest([0.30, 0.25]) == 0.25


@pytest.mark.parametrize("readings", [
    [0.30, None], [None, None], [0.30], [0.3, 0.3, 0.3], [], [0.30, math.nan], [math.inf, 0.30], [0.30, 0.0], [-0.1, 0.30],
])
def test_missing_or_bad_reading_is_nan(readings):
    assert math.isnan(tof_nearest(readings))


def test_missing_reading_blocks_motion():
    far = Clearances(item_m=0.5, person_m=0.5)
    assert not gap_violation(Clearances(tof_nearest([0.5, 0.6]), 0.5), far, 0.02)
    assert gap_violation(Clearances(tof_nearest([0.5, None]), 0.5), far, 0.02)
