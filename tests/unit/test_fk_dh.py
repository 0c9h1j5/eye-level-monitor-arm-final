"""D06-3 DH 표 시험: 표준 DH로 계산한 FK가 MuJoCo 모델(models/monitor_arm_v4.xml)의 screen_center site와 같은가."""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_fk_dh as fk  # noqa: E402

KEYS = ["sit", "lean", "recline", "stand", "head_forward"]


@pytest.fixture(scope="module")
def errors():
    return fk.keyframe_errors()


@pytest.mark.parametrize("key", KEYS)
def test_keyframe_pose(errors, key):
    pos, rot = errors[key]
    assert pos < fk.POS_TOL
    assert rot < fk.ROT_TOL


def test_random_angles_over_joint_ranges():
    """5자세는 서로 비슷해 부호 오류를 놓칠 수 있어, 관절 범위 전체의 무작위 각도도 본다."""
    pos, rot = fk.random_errors(n=500, seed=0)
    assert pos < fk.POS_TOL
    assert rot < fk.ROT_TOL


def test_zero_pose_screen_center():
    T = fk.fk(np.zeros(6))
    assert np.allclose(T[:3, 3], [-0.1456, 0.2, 1.59515], atol=1e-12)
    assert np.allclose(T[:3, :3], [[0, 1, 0], [-1, 0, 0], [0, 0, 1]], atol=1e-12)


def test_joint_ranges_match_model():
    m = mujoco.MjModel.from_xml_path(str(fk.MODEL))
    assert np.allclose(np.degrees(m.jnt_range[:6]), fk.RANGE_DEG, atol=0.01)
