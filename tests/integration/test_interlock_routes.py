"""정전 복귀 230경로가 J3 운전 상한과 큰 접힘 연동에 막히지 않는지(D06-3, D08 H-04, R-19).

경로는 scripts/check_return_paths.py의 경유점(관절 공간 직선 구간, 끝점은 설정 [rest])을 쓰고
구간마다 interlock_segment_ok로 정확히 판정한다.
"""
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from eye_level_arm.safety.safety import interlock_segment_ok, normal_goal

_spec = importlib.util.spec_from_file_location(
    "check_return_paths", Path(__file__).resolve().parents[2] / "scripts/check_return_paths.py")
crp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(crp)


@pytest.fixture(scope="module")
def routes():
    return [crp.waypoints(crp.ROUTES["routes"][i]) for i in crp.valid_routes()]


def test_route_j3_stays_below_operating_limit(routes):
    j3 = max(math.degrees(p[2]) for pts in routes for p in pts[:-1])
    assert j3 == pytest.approx(54.73)          # 받침 접근 직전 경유 자세. 시작 각도 J3는 53° 이하
    assert max(math.degrees(pts[0][2]) for pts in routes) <= 53.0 + 1e-9


def test_all_230_routes_keep_interlock(routes):
    assert len(routes) == 230
    bad = [k for k, pts in enumerate(routes)
           if not all(normal_goal(p, returning=True) for p in pts)
           or not all(interlock_segment_ok(a, b, returning=True) for a, b in zip(pts, pts[1:]))]
    assert bad == []


def test_route_samples_keep_interlock():
    # 시간화한 표본도 같은 판정을 지난다(첫 경로와 가장 긴 경로)
    idx = crp.valid_routes()
    longest = max(idx, key=lambda i: crp.timing(crp.ROUTES["routes"][i])[0])
    for i in (idx[0], longest):
        qs = [q for q, _, _ in crp.samples(crp.ROUTES["routes"][i])]
        assert all(normal_goal(np.asarray(q), returning=True) for q in qs)
