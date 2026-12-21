from eye_level_arm.config import load_config
from eye_level_arm.safety.safety import power_source


def test_supply_and_reserve_design():
    # R-19·23, D06-4: 24 V 버스, 보조전원 4S3P, 10°/s 복귀, 24 s 예산(표본 최대 23.3 s)
    p = load_config()["power"]
    assert (p["bus_v"], p["reserve_layout"]) == (24, "4S3P")
    assert (p["return_deg_s"], p["descent_s"]) == (10, 24.0)
    assert p["descent_s"] >= 23.3
    assert (p["cap_min_f"], p["esr_max_ohm"]) == (2.6, 0.19)


def test_reserve_only_on_outage():
    assert power_source(True, True) == "external"
    assert power_source(True, False) == "external"
    assert power_source(False, True) == "reserve"
    assert power_source(False, False) == "none"
