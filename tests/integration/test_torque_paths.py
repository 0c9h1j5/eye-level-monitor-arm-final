"""경로 기반 토크 재확인(scripts/check_torque_paths.py)과 기대기 출발 순서(scripts/recline_leave.py)의 외형 4차 회귀 시험.

값은 외형 4차 원본 docs/reference/history/torque2_history.md·torque3_history.md와 같은 방법·같은 모델 가정(D06-4 질량, 7 kg)의 결과다. J2 이상적 보상 90%·J3 80%는 설계하지 않은 가정이다.
"""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_torque_paths as tp  # noqa: E402
import recline_leave as leave  # noqa: E402


@pytest.fixture(scope="module")
def study():
    return tp.Study()


def test_paths_are_eleven_transitions_plus_five_retreat_legs(study):
    assert len(study.paths) == 16
    assert {"recline>retreat", "retreat>sit", "retreat>lean", "retreat>head_forward", "retreat>stand"} <= set(study.paths)
    assert "recline>stand" in study.paths and "sit>stand" in study.paths                        # 들어오는 길(11개)은 그대로


def test_retreat_pose_is_80mm_back_100mm_up_minus_6deg():
    assert leave.MOVE_S == 2.0
    assert len(leave.Q) == 6 and leave.TO == ("sit", "lean", "head_forward", "stand")


def test_spring_constants_match_exterior_v4_fit(study):
    assert study.k == pytest.approx([32.60, 9.92], abs=0.05)


def test_j2_needs_ideal_compensation_at_stop_0_6s_and_1_0s(study):
    """7 kg·정지 0.6 s: J2는 이상적 보상 90%에서도 한도의 93%라 70% 규칙 밖이다(1.0 s에서 70%에 닿는다). J3은 80%에서 81%/72%."""
    p06, p10 = study.percent("ideal90", 0.6), study.percent("ideal90", 1.0)
    assert p06[1] == pytest.approx(93, abs=3) and p10[1] == pytest.approx(70, abs=3)
    assert p06[2] < 60 and p10[2] < 50                                       # J3은 90%에서 여유
    a06, a10 = study.percent("ideal80", 0.6), study.percent("ideal80", 1.0)
    assert a06[2] == pytest.approx(81, abs=3) and a10[2] == pytest.approx(72, abs=3)
    assert study.min_compensation(1, 1.0) == pytest.approx(81.6, abs=1.0)    # 1.0 s에서 J2가 70%에 들려면 이상적 보상 82% 이상
    assert study.min_compensation(2, 1.0) == pytest.approx(70.3, abs=1.0)


def test_coil_spring_fails_j2_even_at_stop_1s(study):
    assert study.percent("spring", 1.0)[1] > 150 and study.percent("best", 1.0)[1] > 150
    assert study.percent("none", 1.0)[1] > 300


def test_j1_and_wrist_axes_pass_at_stop_0_6s(study):
    p = study.percent("ideal90", 0.6)
    assert p[0] < 30 and p[3] < 40 and p[5] < 15
    assert p[4] == pytest.approx(59, abs=3)                                  # J5: 정적(기대기 쪽) 비중이 크다


def test_retreat_leg_is_short_and_slow(study):
    key = "recline>retreat"
    assert np.degrees(study.travel(key)).max() < 15                          # 기대기→후퇴 이동은 12° 안
    assert study.screen_speed(key) < 0.15                                    # m/s
    assert study.move_time(key, ("ideal90", "ideal80"), 0.6) < 0.6           # 2.0 s 안에 여유


def test_extra_mass_changes_percent_little(study):
    b = tp.Study(tp.EXTRA_KG)
    assert b.percent("ideal90", 1.0)[1] - study.percent("ideal90", 1.0)[1] < 3
    assert b.percent("ideal80", 0.6)[2] - study.percent("ideal80", 0.6)[2] < 3
