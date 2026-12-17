import numpy as np
import pytest

from eye_level_arm.control.motion import time_profile
from eye_level_arm.safety.safety import working_limits


def test_three_second_move_within_four_second_budget():
    t, progress = time_profile()
    assert (t[0], t[-1]) == (0, 3)
    assert (progress[0], progress[-1]) == (0, 1)
    assert np.all(np.diff(progress) >= 0)
    np.testing.assert_allclose(np.diff(t), 0.002)


@pytest.mark.parametrize("j2,j3,j5,ok", [
    (-74, 35, 11, True), (-74.01, 35, 11, False), (-60, 34, 11, True),
    (-60.01, 34.99, 11, False), (10, 105, -100, True), (10.01, 105, -100, False),
    (0, 105, -100.01, False), (0, 105, 11.01, False), (0, 105.01, 11, False),
    (0, 120, -12, True), (0, 120, -11.99, False), (0, 132, -49, True),
    (0, 132, -48.99, False), (0, 150, -93, True), (0, 150, -92.99, False),
    (75, -142.5, -100, False),
])
def test_working_limits_exclude_rest_pose(j2, j3, j5, ok):
    assert working_limits(j2, j3, j5) is ok
