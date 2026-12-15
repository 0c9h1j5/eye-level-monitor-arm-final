"""J1 기둥–위팔 25 mm 틈의 J2 소프트 한계 경계(빠른 시험). 도달성 재계산은 느려 scripts/check_j2_soft_limit.py로 돌린다.

결과: lean·head_forward가 한계 밖이고 한계로 줄이면 lean이 닿지 않아(최대 눈–화면 거리 약 383 mm) 각도 제한은 **적용하지 않았다**.
이 시험은 그 미적용 상태(모델 J2 ±100°)도 단언한다.
"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import check_j2_soft_limit as j2  # noqa: E402
import check_reach as cr  # noqa: E402


@pytest.fixture(scope="module")
def reach():
    return cr.Reach(str(cr.ROOT / "models/monitor_arm_v4.xml"))


def test_boundary_is_25mm_and_symmetric(reach):
    m, d = reach.m, reach.d
    lim = j2.soft_limit_rad(m, d)
    assert np.degrees(lim) == pytest.approx(59.49, abs=0.01)
    assert j2.pillar_gap_m(m, d, lim) == pytest.approx(0.025, abs=1e-7)
    assert j2.pillar_gap_m(m, d, -lim) == pytest.approx(0.025, abs=1e-7)
    assert j2.pillar_gap_m(m, d, lim + np.radians(0.01)) < 0.025
    assert j2.sweep_monotonic(m, d, lim)[0]


def test_five_postures_against_limit(reach):
    m, d = reach.m, reach.d
    lim = j2.soft_limit_rad(m, d)
    outside = [k for k in cr.KEYS if abs(m.key_qpos[reach.key[k]][j2.J2]) > lim]
    assert outside == ["lean", "head_forward"]
    lean = m.key_qpos[reach.key["lean"]][j2.J2]
    assert j2.pillar_gap_m(m, d, lean) * 1000 == pytest.approx(12.4, abs=0.1)   # 외형 4차 원본의 13.1 mm와 0.7 mm 다름(원인 미규명)


def test_limit_is_not_applied(reach):
    # 숙이기가 한계로는 닿지 않아 모델의 J2 범위는 ±100° 그대로다
    assert np.degrees(reach.m.jnt_range[j2.J2]) == pytest.approx([-100, 100], abs=1e-3)
