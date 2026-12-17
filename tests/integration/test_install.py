"""설치 물리 값(2026-12-14 9단계 개편 뒤에도 sit 설치·모니터 감지·균형 계산은 같다; 앞 표현 "전원 먼저 → 모니터 → 나사 균형")과 J2·J3 브레이크 + J2 가스 스프링 구성의 회귀 시험. scripts/check_install.py."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_install as ci   # noqa: E402

FS = ci.factory_setting()
RULE_NM = ci.ct.RULE * ci.BRAKE_J23[1]          # 21.0 N·m


def frac(j, kg, pose):
    return abs(ci.pose_net(j, FS[j][0], kg, pose)) * ci.ct.MARGIN / RULE_NM


def test_brakes_only_on_j2_j3():
    assert set(ci.BRAKE_J23) == {1, 2}
    assert ci.BRAKE_J23[1] == pytest.approx(30.0)


def test_install_pose_sit_brake_rule_at_v4():
    """외형 4차 값(2026-12-14 다시 계산): sit에서 모니터 없음·2 kg의 J2는 규칙 한계(94%·101%)이고, 7 kg는 J2 119%·J3 169%로 규칙(70%) 밖이다.
    v3에서는 0~7 kg 모두 한계 안이었다. 못 맞추는 값을 숨기지 않고 못 박는다(D06-4 브레이크 유지 토크는 미해결)."""
    assert frac(1, 0.0, "sit") == pytest.approx(0.94, abs=0.02)
    assert frac(1, 2.0, "sit") == pytest.approx(1.01, abs=0.02)
    assert frac(1, 7.0, "sit") > 1.0 and frac(2, 7.0, "sit") > 1.0
    assert frac(2, 0.0, "sit") < 0.1


def test_no_load_outside_sit_at_v4():
    # v4 기대기는 모니터 없이 두면 J2 브레이크 규칙의 2.6배다 → 모니터 없는 상태의 출하·설치 자세는 기대기가 아니다. lean·stand·head_forward는 안이다.
    assert frac(1, 0.0, "recline") > 2.0
    for pose in ("lean", "stand", "head_forward"):
        assert frac(1, 0.0, pose) < 1.0, pose


def test_monitor_detection_by_j4_j5_torque_at_v4():
    """v4 sit 자세: J4 토크 변화만으로는 2 kg 단계가 잡음의 3배에 못 미친다(2.2배)·5회 평균 무게 오차 0.41 kg(목표 0.3 kg 미충족). J5는 3.1배로 구분된다."""
    P = ci.P["sit"]
    d = {}
    for kg in (0.0, 2.0, 7.0):
        ci.ct.set_payload(ci.h.m, max(kg, 1e-4))
        stiff = ci.h.m.jnt_stiffness.copy()
        ci.h.m.jnt_stiffness[:] = 0
        d[kg] = ci.ct.needed_torque(ci.h.m, ci.h.d, P)
        ci.h.m.jnt_stiffness[:] = stiff
    dj4 = abs(d[2.0][3] - d[0.0][3]) / ci.SIGMA[3]
    dj5 = abs(d[2.0][4] - d[0.0][4]) / ci.SIGMA[4]
    assert 2.0 < dj4 < 3.0 < dj5 < 3.5
    per_kg = abs(d[7.0][3] - d[0.0][3]) / 7.0
    err = ci.SIGMA[3] / 5 ** 0.5 / per_kg
    assert 0.35 < err < 0.45


@pytest.mark.parametrize("stops,lo,hi", [(True, -110.0, -90.0), (False, -145.0, -135.0)])
def test_j4_j5_sag_when_unpowered_with_j2_j3_braked(stops, lo, hi):
    """J2·J3 브레이크만 걸고 J4·J5·J6를 놓았을 때 stand·lean에서 가장 많이 처지는 값(mm, v4)."""
    for kg in (2.0, 7.0):
        low = min(ci.j45_sag(kg, st, stops)[0] for st in ("stand", "lean"))
        assert lo < low < hi


def test_design_torque_j2_gas_j3_coil_with_brake_mass_at_v4():
    withb, _ = ci.design_mixed({1: ci.cb.BRAKE23[3], 2: ci.cb.BRAKE23[3]})
    lim = ci.ct.RULE * ci.ct.available(ci.ct.NEMA23_EG23)
    assert withb[2] == pytest.approx(19.18, abs=0.05)      # J3 91%(정지 0.6 s): 브레이크 질량을 얹고도 규칙 안
    assert withb[1] == pytest.approx(67.5, abs=0.5) and withb[1] > lim   # v4 J2: 가스 스프링 근사에서 규칙 밖(322%). 통과하려면 이상적 보상 90% 이상이 필요(check_torque_paths.py)
    assert all(withb[j] <= lim for j in (0, 2, 3, 4))


def test_bom_overrun_brakes_plus_gas():
    add = 2 * ci.cb.BRAKE23[2]
    low = (ci.BASE_USD[0] + add) * ci.KRW / 1e4
    high = (ci.BASE_USD[1] + add) * ci.KRW / 1e4
    assert low == pytest.approx(81.6, abs=0.1) and low - ci.BUDGET == pytest.approx(1.6, abs=0.1)   # 뒤 ToF 제외 뒤 현행(옛 84.0·+4.0)
    assert high == pytest.approx(89.8, abs=0.1)
