"""클램프 당김력·넘어짐 여유 계산(scripts/check_clamp.py).
검증: 외형 4차 원본 모델에서 원본 보고서 값(당김 60.1 N, 넘어짐 여유 -92.7 mm)이 다시 나오는지.
회귀 조건: 이 저장소 모델(monitor_arm_v4.xml) 7 kg 모니터 + 추가 질량. 질량 가정은 D06-4 이전 기록 참고.
시험이 지키는 것은 계산 방식과 결론(클램프 없이는 넘어짐)이며, 당김력이 허용되는지는 판정하지 않는다(허용 한도가 문서에 없다)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_clamp as cc  # noqa: E402


def test_clamp_formula_two_screws_and_front_screw_only():
    # 전복 모멘트 M을 두 나사가 받침 앞 모서리로부터의 거리에 비례해 나눠 받는다. 한 나사만이면 앞 나사가 M/d_min.
    margin, moment, pull, one = cc.clamp_loads(10.0, cc.Y_FRONT - 0.1)
    assert margin == pytest.approx(-100.0)
    assert moment == pytest.approx(10.0 * 9.81 * 0.1, rel=1e-3)
    d = [y - cc.Y_FRONT for y in cc.Y_SCREWS]
    assert pull == pytest.approx(moment * sum(d) / sum(x * x for x in d))
    assert one == pytest.approx(moment / min(d))
    assert one > pull


def test_no_pull_when_center_of_mass_is_over_the_base():
    margin, moment, pull, one = cc.clamp_loads(10.0, cc.Y_FRONT + 0.05)
    assert margin == pytest.approx(50.0)
    assert moment == 0 and pull == 0 and one == 0


@pytest.fixture(scope="module")
def original():
    return cc.sweep(str(ROOT / "models/monitor_arm_exterior_v4.xml"))


@pytest.fixture(scope="module")
def current():
    return cc.sweep(str(ROOT / "models/monitor_arm_v4.xml"), kg=7.0, extra_mass=True)


def test_reproduces_original_report(original):
    assert original["worst"][2] == pytest.approx(cc.ORIGINAL["pull_n"], abs=0.5)
    assert original["min_margin_mm"] == pytest.approx(cc.ORIGINAL["margin_mm"], abs=0.5)
    assert original["total_kg"] == pytest.approx(14.59, abs=0.01)


def test_current_model_7kg_with_extra_mass(current):
    # 단일 질량 기준(monitor_arm_v4.xml 13.85 kg + 모니터 7 kg + 추가 질량 0.70 kg = 21.55 kg)
    assert current["total_kg"] == pytest.approx(21.55, abs=0.01)
    assert current["worst"][2] == pytest.approx(163.4, abs=1.0)
    assert current["worst"][3] == pytest.approx(189.5, abs=1.5)
    assert current["min_margin_mm"] == pytest.approx(-170.7, abs=1.0)


def test_conclusion_does_not_flip_but_load_grows(original, current):
    # 결론(클램프 없이는 넘어짐)은 같고, 당김력은 원본 보고의 약 2.7배다.
    assert original["min_margin_mm"] < 0 and current["min_margin_mm"] < 0
    assert current["worst"][2] / original["worst"][2] == pytest.approx(2.72, abs=0.1)
    assert current["need_base_kg"] > 3 * original["base_kg"]
