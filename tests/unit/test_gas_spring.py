"""J2·J3 가스 스프링 보상 설계2개안의 이상화 계산(scripts/check_gas_spring.py). 부품 규격·가격은 확인 전(추정)이고, 실부품으로는 J2가 한도를 넘는다(D06-3).
MuJoCo 모델에는 스프링이 없다(보상 토크를 계산에서 빼는 가정값 방식). 여기서는 계산 결과의 구조와 70% 규칙 판정만 못 박는다."""
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent.parent


@pytest.fixture(scope="module")
def out():
    return subprocess.run([sys.executable, str(ROOT / "scripts/check_gas_spring.py")], cwd=ROOT, capture_output=True, text=True, check=True).stdout


def row(out, stop, kg):
    block = out.split(f"정지 {stop} s: 동적")[1].split("정지")[0] if stop == 0.6 else out.split(f"정지 {stop} s: 동적")[1].split("[참고]")[0]
    return next(l for l in block.splitlines() if l.strip().startswith(f"{kg} kg"))


def pct(text, joint):
    # "조절 J2  14.0( 67%) J3   8.1( 39%)" 형태에서 해당 관절의 %
    seg = text.split("|")[1] if "|" in text else text
    return int(seg.split(joint)[1].split("(")[1].split("%")[0])


def test_structure_j3_depends_on_forearm_absolute_angle(out):
    assert "J3 토크 f(u)" in out and "J2−J3 g(q2)" in out


def test_stop_1s_adjustable_passes_70_percent_rule_for_5_6_7kg(out):
    for kg in (5, 6, 7):
        r = row(out, 1.0, kg)
        assert pct(r, "J2") < 100 and pct(r, "J3") < 100, r


def test_stop_1s_adjustable_7kg_values(out):
    r = row(out, 1.0, 7)
    assert pct(r, "J2") == pytest.approx(67, abs=2) and pct(r, "J3") == pytest.approx(39, abs=2)


def test_fixed_setting_fails_for_light_monitor_and_needs_adjustment(out):
    """고정 스프링은 7 kg에 맞춰져 2 kg에서 규칙을 넘는다(조절 나사가 필요한 근거). 이 실패를 못 박는다."""
    r = row(out, 1.0, 2).split("|")[0]
    assert pct("|" + r, "J2") > 100 or int(r.split("J2")[1].split("(")[1].split("%")[0]) > 100


def test_stop_0p6_does_not_pass_for_all_loads(out):
    """정지 0.6 s에서는 J2가 모든 무게에서 통과하지 못한다(정지 1.0 s가 조건인 근거)."""
    assert any(pct(row(out, 0.6, kg), "J2") >= 100 for kg in (2, 5, 6, 7))
