import importlib.util
from pathlib import Path

import pytest

from eye_level_arm.config import load_config
from eye_level_arm.safety.safety import power_source

_spec = importlib.util.spec_from_file_location(
    "check_reserve_bank", Path(__file__).resolve().parents[2] / "scripts/check_reserve_bank.py")
check_reserve_bank = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check_reserve_bank)


def test_supply_and_reserve_design():
    # R-19·23, D06-4: 24 V 버스, 보조전원 후보 4S6P, 10°/s 복귀, 도착 기한은 최장 경로보다 길다
    p = load_config()["power"]
    assert (p["bus_v"], p["reserve_layout"], p["reserve_modules"]) == (24, "4S6P", 24)
    assert p["reserve_series"] * p["reserve_parallel"] == p["reserve_modules"]
    assert (p["return_deg_s"], p["descent_s"]) == (10, 30.0)
    assert p["descent_s"] > p["longest_return_s"] == 27.83  # 2026-12-22 관절 가속 한도 재시간화·v14r 쉬는 자세 끝점(이전 26.18·27.16 s)
    assert (p["cap_min_f"], p["esr_max_ohm"]) == (5.2, 0.095)


def test_ideal_discharge_energy_arithmetic():
    # 산술 확인만 한다: 설계 전압에서 6 V까지의 이상 방전량. 저항·효율·단자전압을 보지 않으므로 복귀 보장이 아니다.
    p = load_config()["power"]
    v = 4 * p["charge_module_v"]
    per_parallel = p["module_f"] * p["eol_factor"] / 4
    ideal = {n: 0.5 * per_parallel * n * (v ** 2 - p["min_stack_v"] ** 2) for n in (3, 4, 6)}
    assert [round(ideal[n], 1) for n in (3, 4, 6)] == [357.4, 476.5, 714.8]


@pytest.fixture(scope="module")
def worst():
    return check_reserve_bank.load_worst()


@pytest.mark.parametrize("parallel,expected", [(3, 0), (4, 0), (5, 10), (6, 10)])
@pytest.mark.parametrize("open_module", [False, True])
def test_terminal_voltage_on_hardest_routes(worst, parallel, expected, open_module):
    # D06-4: 보수 손실 가정에서 요구 에너지가 큰 경로 10개(최대 419.0 J 경로 168 포함).
    # 4S4P는 단자전압 6 V 하한에 걸려 모두 실패하고, 4S5P·4S6P는 정상·모듈 하나 개방 모두 통과한다.
    p, m, idx = worst
    assert 168 in idx and 135 in idx
    ok, vmin = check_reserve_bank.bank(p, m, 4, parallel, open_module)
    assert int(ok.sum()) == expected
    if parallel == 6:
        assert vmin > 9.0  # 6 V 하한까지 3 V 이상 여유


def test_reserve_only_on_outage():
    assert power_source(True, True) == "external"
    assert power_source(True, False) == "external"
    assert power_source(False, True) == "reserve"
    assert power_source(False, False) == "none"


@pytest.mark.parametrize("bad", ["nan", "empty_row", "shape"])
def test_bank_rejects_invalid_input(worst, bad):
    # 잘못된 입력은 통과로 판정하지 않고 명시적으로 실패시킨다.
    p, m, _ = worst
    p, m = p[:2].copy(), m[:2].copy()
    if bad == "nan":
        p[0, 0] = float("nan")
    elif bad == "empty_row":
        m[1, :] = False
    else:
        m = m[:, :-1]
    with pytest.raises(ValueError):
        check_reserve_bank.bank(p, m, 4, 6)


def test_stored_routes_match_settings():
    # 저장한 경로 파일의 표본 간격과 비모터 부하가 설정과 같아야 한다.
    import numpy as np
    d = np.load(check_reserve_bank.DATA)
    assert float(d["dt_s"]) == 0.01
    assert float(d["nonmotor_W"]) == load_config()["power"]["nonmotor_w"]


@pytest.mark.parametrize("dt_s,step_s", [(0.0, 0.001), (0.01, 0.0), (0.01, 0.03), (0.01, 0.003), (float("nan"), 0.001)])
def test_bank_rejects_invalid_integration_steps(worst, dt_s, step_s):
    # 표본 간격과 적분 간격은 양의 유한값이고 표본 간격이 적분 간격의 정수 배여야 한다.
    p, m, _ = worst
    with pytest.raises(ValueError):
        check_reserve_bank.bank(p[:1], m[:1], 4, 6, dt_s=dt_s, step_s=step_s)
