from eye_level_arm.config import load_config
from eye_level_arm.safety.safety import power_source


def test_supply_and_reserve_design():
    # R-19·23, D06-4: 24 V 버스, 보조전원 4S4P, 10°/s 복귀, 도착 기한은 최장 경로보다 길다
    p = load_config()["power"]
    assert (p["bus_v"], p["reserve_layout"], p["reserve_modules"]) == (24, "4S4P", 16)
    assert (p["return_deg_s"], p["descent_s"]) == (10, 30.0)
    assert p["descent_s"] > p["longest_return_s"] == 26.18
    assert (p["cap_min_f"], p["esr_max_ohm"]) == (3.5, 0.14)


def test_reserve_energy_covers_worst_return_demand():
    # D06-4: 수명 말기 4S4P의 18.4 → 6 V 사용 에너지가 Rev.4j 보수 손실 가정의 최대 출력 에너지 419.0 J보다 크다.
    p = load_config()["power"]
    parallel = p["reserve_modules"] // 4
    c = p["module_f"] * p["eol_factor"] / 4 * parallel
    v = 4 * p["charge_module_v"]
    usable = 0.5 * c * (v ** 2 - p["min_stack_v"] ** 2)
    assert round(usable, 1) == 476.5
    assert usable > 419.0
    assert 0.5 * (p["module_f"] * p["eol_factor"] / 4 * 3) * (v ** 2 - p["min_stack_v"] ** 2) < 419.0  # 4S3P는 부족


def test_reserve_only_on_outage():
    assert power_source(True, True) == "external"
    assert power_source(True, False) == "external"
    assert power_source(False, True) == "reserve"
    assert power_source(False, False) == "none"
