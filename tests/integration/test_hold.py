"""전원 없이 스프링이 받치는지(check_hold.py)와 일찍 감지(check_paths.py)의 회귀 시험."""
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_hold as h   # noqa: E402


@pytest.mark.parametrize("kind", ["coil", "gas"])
def test_max_setting_net_torque_positive_but_arm_still_sags_at_v4(kind):
    s = {j: h.setting_for(kind, j, 7.0, "up") for j in (1, 2)}
    for kg in (0.0, 2.0, 7.0):
        for j in (1, 2):
            assert h.net(kind, j, s[j], kg).min() >= -1e-6
        # v3와 달리 외형 4차에서는 J2·J3 스프링을 최대로 조여도 전원이 꺼지면 처진다(쓸 수 있는 처짐 한도 -20 mm 밖):
        # 처짐은 sit에서 약 -70~-133 mm. 이 한계는 숨기지 않고 못 박는다. 이것이 J2·J3 브레이크(확정)를 쓰는 이유다.
        drop = h.unpowered_drop(kind, s, kg, "sit")[1]
        assert drop < -20


@pytest.mark.parametrize("kind", ["coil", "gas"])
def test_balanced_setting_does_not_hold_unpowered(kind):
    """한계를 그대로 기록한다: 맞춘 뒤에는 마찰 없이 처진다."""
    s = {j: h.setting_for(kind, j, 7.0, "mid") for j in (1, 2)}
    assert h.unpowered_drop(kind, s, 7.0, "sit")[1] < -50


@pytest.mark.parametrize("kind", ["coil", "gas"])
def test_never_sag_setting_exceeds_motor_rule_at_7kg(kind):
    stop = h.stop_torque()
    lim = h.ct.RULE * h.ct.available(h.ct.NEMA23_EG23)
    assert max(h.motor_design(kind, j, h.setting_for(kind, j, 7.0, "up"), 7.0, stop) for j in (1, 2)) > lim


def test_early_detection_keeps_person_gap():
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_paths.py")], capture_output=True, text=True, check=True).stdout
    assert out.count("헛정지 없음") == 1
    assert "정지 1.0 s에서 선 뒤 최소 R-10: 50.0 mm" in out
