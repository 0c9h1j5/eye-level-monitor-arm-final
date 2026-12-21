"""J1 기둥–위팔 25 mm 틈의 J2 소프트 한계(|J2| ≤ 59.49°)와 이동 경로 검증(빠른 시험). 도달성 재계산은 느려 scripts/check_j2_soft_limit.py로 돌린다.

결과(2026-12-15 적용): 숙이기(lean)·고개 내밀기(head_forward)는 화면을 옮기지 않는 경고 자세라 이동 목표가 아니므로 참고점이다.
실제 이동 경로(앉기·기대기·서기 사이, 기대기 → 후퇴 → 목표, 장착 위치 sit로 가는 길)는 모두 한계 안(최대 |J2| 59.318°, sit)이라 한계를 적용했다.
모델의 J2 관절 범위(±100°)와 형상은 그대로다.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_j2_soft_limit as j2  # noqa: E402
import check_reach as cr  # noqa: E402
import eye_level_arm.safety.safety as safety  # noqa: E402

REFERENCE = {"lean", "head_forward"}


@pytest.fixture(scope="module")
def reach():
    return cr.Reach(str(cr.ROOT / "models/monitor_arm_v4.xml"))


@pytest.fixture(scope="module")
def paths(reach):
    return j2.audit_paths(reach, cr.J2_SOFT_LIMIT_RAD, n=801)


def test_boundary_is_25mm_and_symmetric(reach):
    m, d = reach.m, reach.d
    lim = j2.soft_limit_rad(m, d)
    assert np.degrees(lim) == pytest.approx(59.49, abs=0.01)
    assert j2.pillar_gap_m(m, d, lim) == pytest.approx(0.025, abs=1e-7)
    assert j2.pillar_gap_m(m, d, -lim) == pytest.approx(0.025, abs=1e-7)
    assert j2.pillar_gap_m(m, d, lim + np.radians(0.01)) < 0.025
    assert j2.sweep_monotonic(m, d, lim)[0]


def test_applied_value_is_floor_of_boundary_and_shared(reach):
    lim = j2.soft_limit_rad(reach.m, reach.d)
    assert cr.J2_SOFT_LIMIT_RAD == safety.J2_SOFT_LIMIT_RAD == 1.0382
    assert cr.J2_SOFT_LIMIT_RAD <= lim < cr.J2_SOFT_LIMIT_RAD + np.radians(0.01)
    assert j2.pillar_gap_m(reach.m, reach.d, cr.J2_SOFT_LIMIT_RAD) >= 0.025
    ovr = json.loads((ROOT / "models/exterior_v4/overrides.json").read_text(encoding="utf8"))["j2_soft_limit"]
    assert ovr["rad"] == cr.J2_SOFT_LIMIT_RAD and set(ovr["reference_poses"]) == REFERENCE
    assert set(cr.REFERENCE_KEYS) == REFERENCE


def test_five_postures_against_limit(reach):
    m, d = reach.m, reach.d
    outside = [k for k in cr.KEYS if abs(m.key_qpos[reach.key[k]][j2.J2]) > cr.J2_SOFT_LIMIT_RAD]
    assert outside == ["lean", "head_forward"]                    # 둘 다 참고점이다
    assert set(outside) == set(cr.REFERENCE_KEYS)
    for k in j2.REAL_POSES:                                       # 이동 목표 sit·recline·stand는 안
        assert abs(m.key_qpos[reach.key[k]][j2.J2]) <= cr.J2_SOFT_LIMIT_RAD
        assert safety.j2_within_soft_limit(m.key_qpos[reach.key[k]][:6])
    assert not safety.j2_within_soft_limit(m.key_qpos[reach.key["lean"]][:6])
    lean = m.key_qpos[reach.key["lean"]][j2.J2]
    assert j2.pillar_gap_m(m, d, lean) * 1000 == pytest.approx(12.4, abs=0.1)   # 외형 4차 원본의 13.1 mm와 0.7 mm 다름(원인 미규명)


def test_real_paths_stay_inside_limit(paths):
    real = [p for p in paths if p["kind"] == "real"]
    assert {(p["from"], p["to"]) for p in real} == {
        ("sit", "recline"), ("sit", "stand"), ("stand", "sit"), ("stand", "recline"),
        ("recline", "retreat"), ("retreat", "sit"), ("retreat", "stand"), ("power_on", "sit")}
    for p in real:
        assert p["inside"], p
        assert p["max_rad"] <= cr.J2_SOFT_LIMIT_RAD
        assert p["min_gap_mm"] >= 25.0 - 1e-6, p                  # 전 구간 기둥–위팔 틈
    assert max(p["max_deg"] for p in real) == pytest.approx(59.318, abs=0.01)    # sit 쪽 끝(여유 0.17°)
    by = {(p["from"], p["to"]): p for p in real}
    assert by["recline", "retreat"]["max_deg"] == pytest.approx(10.382, abs=0.01)
    assert by["retreat", "stand"]["max_deg"] == pytest.approx(23.818, abs=0.01)
    assert by["stand", "recline"]["max_deg"] == pytest.approx(23.818, abs=0.01)
    assert by["power_on", "sit"]["max_deg"] == pytest.approx(59.318, abs=0.01)


def test_reference_paths_are_outside_and_not_real_moves(paths):
    ref = [p for p in paths if p["kind"] == "reference"]
    assert len(ref) == 14 and all(not p["inside"] for p in ref)
    assert all({p["from"], p["to"]} & REFERENCE for p in ref)
    assert max(p["max_deg"] for p in ref) == pytest.approx(83.744, abs=0.01)


def test_limit_is_applied_as_soft_limit_only(reach):
    # 모델의 J2 관절 범위(±100°)·형상은 그대로, 한계는 명령·검증에 거는 소프트 한계다
    assert np.degrees(reach.m.jnt_range[j2.J2]) == pytest.approx([-100, 100], abs=1e-3)
    assert np.degrees(reach.lim[j2.J2]) == pytest.approx([-100, 100], abs=1e-3)
