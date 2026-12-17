from eye_level_arm.config import load_config
from eye_level_arm.safety.safety import power_source


def test_supply_and_reserve_design():
    p = load_config()["power"]
    assert (p["voltage_v"], p["max_w"]) == (48, 240)
    assert p["reserve_cycles"] == 14
    assert p["descent_s"] == 8.0
    assert p["capacity_wh"] // p["cycle_wh_max"] == 14


def test_reserve_only_on_outage():
    assert power_source(True, True) == "external"
    assert power_source(True, False) == "external"
    assert power_source(False, True) == "reserve"
    assert power_source(False, False) == "none"
