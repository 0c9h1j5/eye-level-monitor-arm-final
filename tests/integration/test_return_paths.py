"""정전 복귀 경로 재시간화와 보조전원 전수 검산(R-19, D06-4 ⑤, D08 결정 기록).

G-H1 10°/s 경로 표본 중 시작 각도가 관절 범위 안인 230개 전부를 다시 시간화한다. 2026-12-22 이전 배분은
가속 20°/s²를 모든 관절에 써서 관절 가속 한도를 넘었다. 새 배분은 한도를 넘는 경로가 0개여야 한다.
"""
import importlib.util
from pathlib import Path

import numpy as np
import pytest

from eye_level_arm.config import load_config

_spec = importlib.util.spec_from_file_location(
    "check_return_paths", Path(__file__).resolve().parents[2] / "scripts/check_return_paths.py")
crp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(crp)

CFG = load_config()
LIMIT = np.asarray(CFG["joint"]["cmd_accel_deg_s2"], float)
P = CFG["power"]


@pytest.fixture(scope="module")
def idx():
    return crp.valid_routes()


def test_route_set_is_230_of_240(idx):
    assert len(crp.ROUTES["routes"]) == 240
    assert len(idx) == 230


def test_segment_time_respects_both_limits():
    # J6 92° 한 관절: 10°/s 사다리꼴, 가속 14.4°/s² → 92/10 + 10/14.4 s
    t, ta = crp.segment_time([0, 0, 0, 0, 0, 92], [10] * 6, [14.4] * 6)
    assert t == pytest.approx(9.2 + 10 / 14.4) and ta == pytest.approx(10 / 14.4)
    # 짧은 이동은 삼각: 2·√(d/a)
    t, ta = crp.segment_time([0, 0, 0, 1.0, 0, 0], [10] * 6, LIMIT)
    assert t == pytest.approx(2 * np.sqrt(1.0 / 6.4)) and ta == pytest.approx(t / 2)


def test_retimed_paths_end_at_v14r_rest_pose(idx):
    # v14r 쉬는 자세(J2 +20, J3 +56.6, J4 0)에서 끝나고, 받침 접근은 J3만 마지막 1.87°를 움직인다
    rest = [load_config()["rest"][f"j{k}_deg"] for k in range(1, 7)]
    assert rest[1:4] == [20, 56.6, 0]
    pts = np.degrees(crp.waypoints(crp.ROUTES["routes"][idx[0]]))
    np.testing.assert_allclose(pts[-1][1:], rest[1:], atol=1e-9)
    np.testing.assert_allclose(pts[-1] - pts[-2], [0, 0, P["approach_deg"], 0, 0, 0], atol=1e-9)


def test_old_allocation_exceeded_accel_limits(idx):
    # 이전 배분(가속 20°/s²)은 230경로 모두에서 J2~J6 가속 한도를 넘었다. 최장 26.18 s는 이 배분의 값이다
    rows = [crp.timing(crp.ROUTES["routes"][i], old=True) for i in idx]
    assert max(r[0] for r in rows) == pytest.approx(26.18, abs=1e-6)
    assert sum((r[2] > LIMIT + 1e-9).any() for r in rows) == 230


def test_retimed_paths_respect_joint_limits_and_deadline(idx):
    rows = [crp.timing(crp.ROUTES["routes"][i]) for i in idx]
    assert sum((r[2] > LIMIT + 1e-9).any() for r in rows) == 0          # 가속 한도 위반 0
    assert max(r[1].max() for r in rows) <= P["return_deg_s"] + 1e-9    # 복귀 속도 10°/s 이하
    longest = max(r[0] for r in rows)
    assert round(longest, 2) == P["longest_return_s"] == 27.83
    assert longest < P["descent_s"]


def test_reserve_4s6p_passes_all_230_retimed_routes(idx):
    # 가장 보수적인 손실 가정(정지 관절 끝단 유지 동손), 수명 말기·저온, 1 ms 적분
    p, mask = crp.power_set("hold", index=idx)
    for fault, vmin in ((False, 9.50), (True, 8.84)):
        ok, v = crp.check_reserve_bank.bank(p, mask, P["reserve_series"], P["reserve_parallel"], fault)
        assert int(ok.sum()) == 230
        assert round(v, 2) == vmin


def test_all_230_endpoints_are_rest_with_free_j1(idx):
    # 쉬는 자세 정의 하나: J2~J6은 설정 [rest], J1은 출발 각도 그대로(받침 패드가 기둥과 함께 돈다, 명세 decision_fsm 19)
    rest = np.array([load_config()["rest"][f"j{k}_deg"] for k in range(1, 7)])
    for i in idx:
        route = crp.ROUTES["routes"][i]
        end = np.degrees(crp.waypoints(route)[-1])
        np.testing.assert_allclose(end[1:], rest[1:], atol=1e-9)
        assert end[0] == pytest.approx(route["start_deg"][0], abs=1e-9)


def test_all_230_starts_are_inside_j3_operating_range(idx):
    # J3 운전 하한 −85°(2026-12-22 확정)를 넣어도 정전 복귀 230경로의 출발 자세는 모두 범위 안이다
    lo = load_config()["joint"]["j3_operating_min_deg"]
    assert min(crp.ROUTES["routes"][i]["start_deg"][2] for i in idx) >= lo
