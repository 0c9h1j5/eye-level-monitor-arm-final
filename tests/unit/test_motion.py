import numpy as np
import pytest

from eye_level_arm.control.motion import time_profile
from eye_level_arm.safety.safety import working_limits


def test_five_second_move_within_six_second_budget():
    # R-03: 목표 계산 0.1 + 이동 5.0 + 자리 잡기 0.4 + 여유 0.5 = 6.0 s
    t, progress = time_profile()
    assert (t[0], t[-1]) == (0, 5)
    assert (progress[0], progress[-1]) == (0, 1)
    assert np.all(np.diff(progress) >= 0)
    np.testing.assert_allclose(np.diff(t), 0.002)


@pytest.mark.parametrize("j2,j3,j5,ok", [
    # 최종 외형 모델 v14: J2 -35~+20, J3 -164.2~+58.5, J5 ±93 (경계 포함)
    (-35, 0, 0, True), (-35.01, 0, 0, False), (20, 0, 0, True), (20.01, 0, 0, False),
    (0, -164.2, 0, True), (0, -164.21, 0, False), (0, 58.5, 0, True), (0, 58.51, 0, False),
    (0, 0, 93, True), (0, 0, 93.01, False), (0, 0, -93, True), (0, 0, -93.01, False),
    (0, 68.5, 0, False),  # v13c 상한 +68.5는 기둥·받침과 간섭해 정상 범위에서 뺐다
])
def test_working_limits_final_ranges(j2, j3, j5, ok):
    assert working_limits(j2, j3, j5) is ok
