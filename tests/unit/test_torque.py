"""D06-4 PR-A 구동 모델 시험: gravcomp 제거, 기구 불변, 토크 값 범위, 구동기 한도, 스프링 효과.

외형 4차(exterior v4)가 최종 모델이다. 토크 숫자의 범위는 scripts/check_torque.py의 가정 질량(models/monitor_arm_v4.xml의 inertial, D06-4)에 묶여 있다.
v4에서 J2는 7 kg·0.6 s·×1.35가 70% 규칙을 넘는다(아래 시험이 이 사실을 못 박는다). 규칙을 풀어서 통과시키지 않는다.
질량 가정을 바꾸면 이 범위도 같이 고친다.
"""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_torque as ct  # noqa: E402

MODEL = str(ROOT / "models/monitor_arm_v4.xml")


@pytest.fixture(scope="module")
def res():
    return ct.analyze(MODEL)


def test_no_gravcomp_anywhere(res):
    assert res["gravcomp"] == 0.0


def test_kinematics_matches_exterior_v4():
    """다섯 자세에서 화면 가운데 좌표가 v4 기준(overrides.json 자세, 팔 길이 385·302 mm, J1 y 0.174)과 같다."""
    m, d = ct.load(MODEL)
    P = ct.poses()
    assert list(P) == ["sit", "lean", "recline", "stand", "head_forward"]
    sid = m.site("monitor_screen_center").id
    expect = {"sit": (0.0, 0.08, 1.2), "lean": (0.0, 0.206, 1.17), "recline": (0.0, -0.318, 1.207),
              "stand": (0.0, 0.149, 1.56), "head_forward": (0.0, 0.117, 1.19)}
    for k, e in expect.items():
        d.qpos[:6] = P[k]
        mujoco.mj_forward(m, d)
        assert np.allclose(d.site_xpos[sid], e, atol=1e-3), k


def test_static_torque_ranges(res):
    s = res["static_max"][7.0]
    assert s[0] < 0.5 and s[5] < 0.5            # J1·J6는 축이 수직·화면 법선이라 정적 토크 거의 0
    assert 20 < s[1] < 25                       # J2(조절형 스프링 반영, v4 기대기 자세가 지배: 22.8)
    assert 10 < s[2] < 13                       # J3(조절형 스프링 반영: 11.5)
    assert 3.5 < s[3] < 5 and 8 < s[4] < 10     # J4·J5는 스프링 없음(4.3 / 8.9)
    assert res["static_max"][2.0][3] < res["static_max"][5.0][3] < s[3]   # 질량이 늘면 토크가 는다


def test_spring_reduces_j2():
    """스프링을 빼면 다섯 자세 중 J2 정적 최댓값이 늘어난다(7 kg)."""
    m, d = ct.load(MODEL)
    P = ct.poses()
    ct.set_payload(m, 7.0)
    with_spring = max(abs(ct.needed_torque(m, d, P[k])[1]) for k in P)
    m.jnt_stiffness[:] = 0
    without = max(abs(ct.needed_torque(m, d, P[k])[1]) for k in P)
    assert without > 40 and with_spring < 0.7 * without


def test_spring_residual_depends_on_payload_and_adjustable_helps():
    """고정 springref(모델 값)이면 질량·자세에 따라 잔여 부호가 갈린다(v4: 7 kg는 거의 모두 모자람(−), 2 kg는 J3이 과보상(+)).
    조절형은 이 잔여를 줄인다. v4에서는 J2·J3 모두 기대기가 지배 자세다."""
    fixed = ct.analyze(MODEL, adjustable=False)
    adj = ct.analyze(MODEL, adjustable=True)
    for j in (1, 2):
        high = [fixed["static"][7.0][k][j] for k in ct.TARGETS]
        assert min(high) < 0                                        # 7 kg는 모자라는 자세가 있다
        assert adj["static_max"][7.0][j] < np.max(np.abs(high)) + 1e-9
    assert max(fixed["static"][2.0][k][2] for k in ct.TARGETS) > 0   # 2 kg: J3 과보상 자세가 있다
    assert adj["design"][1] < fixed["design"][1] and adj["design"][2] < fixed["design"][2]
    assert fixed["design"][1] == pytest.approx(45.24, abs=0.05) and adj["design"][1] == pytest.approx(41.68, abs=0.05)


def test_margin_is_1_35_owner():
    assert ct.MARGIN == 1.35


def test_actuator_limits_cover_design_torque(res):
    assert np.all(res["forcerange"] >= res["design"] - 1e-9)


def test_hold_pose_not_saturated():
    """실제 중력에서 7 kg(스프링을 맞춘 상태)로 sit 자세를 0.5 s 잡을 때 어느 구동기도 한도에 닿지 않는다."""
    m, d = ct.load(MODEL)
    P = ct.poses()
    ct.set_payload(m, 7.0)
    for j in (1, 2):
        m.qpos_spring[m.jnt_qposadr[j]] = ct.spring_study(MODEL, j)["matched_ref"][7.0]
    d.qpos[:6] = P["sit"]
    d.ctrl[:6] = P["sit"]
    for _ in range(250):
        mujoco.mj_step(m, d)
    assert np.all(np.abs(d.actuator_force[:6]) < 0.99 * m.actuator_forcerange[:6, 1])


def test_available_torque_rules():
    assert ct.available(("x", 1.85, 20, 0.94, 30.0, "")) == pytest.approx(30.0)    # 감속기 허용치가 먼저
    assert ct.available(("x", 0.44, 20, 0.94, 12.0, "")) == pytest.approx(8.272)
    assert ct.available(("x", None, 14, None, None, "")) is None                   # 확인 필요
    assert ct.available(("x", 0.44, 26.85, None, 3.0, "")) == 3.0                  # 상한만 아는 경우


def test_drive_rule_is_70_percent():
    assert ct.RULE == 0.7
    # EG23-G20 가용 30 N·m → 70% = 21 N·m
    av = ct.available(ct.NEMA23_EG23)
    assert 0.7 * av == pytest.approx(21.0)


def test_nema23_eg23_j2_fails_others_pass_at_v4(res):
    av = ct.available(ct.NEMA23_EG23)
    for j in (0, 2, 3, 4):
        assert res["design"][j] <= ct.RULE * av, ct.JOINTS[j]
    # v4 사실: J3은 7 kg·0.6 s에서 한도 21.0의 약 91%로 통과하지만 J2는 41.7 N·m로 한도의 약 198%라 통과하지 못한다.
    # (코일 스프링 기준; D06-4가 요구한 이상적 중력 보상 90% 이상이 있어야 통과한다. 이 못 박는 시험은 일부러 실패를 기록한다.)
    assert res["design"][2] / (ct.RULE * av) == pytest.approx(0.914, abs=0.01)
    assert res["design"][1] > ct.RULE * av
    assert res["design"][1] / (ct.RULE * av) == pytest.approx(1.985, abs=0.02)


def test_owner_limits_7kg_0_6s():
    assert ct.MAX_KG == 7.0 and ct.T_STOP == 0.6


def test_j3_fails_at_7kg_with_0_1s_stop(monkeypatch):
    """정지를 늘린 이유(이력): 같은 부품으로 7 kg를 0.1 s에 세우면 J3이 70% 규칙을 넘는다."""
    monkeypatch.setattr(ct, "T_STOP", 0.1)
    assert ct.analyze(MODEL)["design"][2] > ct.RULE * ct.available(ct.NEMA23_EG23)


def test_stop_1s_lowers_j2_but_still_fails_with_coil(monkeypatch):
    """정지 1 s(USB 0.4+0.6)면 J2 동적 몫이 줄지만 코일 기준에서는 여전히 한도를 넘는다(경로 기반 확인은 check_torque_paths.py)."""
    base = ct.analyze(MODEL)["design"][1]
    monkeypatch.setattr(ct, "T_STOP", 1.0)
    one = ct.analyze(MODEL)["design"][1]
    assert one < base
    assert one > ct.RULE * ct.available(ct.NEMA23_EG23)


def test_factory_preload_before_user_balances():
    """출고 조임 그대로 2·7 kg를 달면 J2는 설계 토크 한도를 넘지만 부품 70% 한도 안이다(S0에서는 움직이지 않고 버티기만 한다)."""
    f = ct.factory_study(MODEL)
    m, _ = ct.load(MODEL)
    limit = ct.RULE * ct.available(ct.NEMA23_EG23)
    assert max(f[2]["worst"].values()) < limit                  # J3(출고 조임): 한도 안
    assert f[1]["worst"][2.0] < limit < f[1]["worst"][7.0]      # v4 J2: 2 kg는 안, 7 kg(28.5)는 한도 21.0 밖
    assert f[1]["worst"][7.0] > m.actuator_forcerange[1, 1] * 0.5


def test_j3_without_spring_far_exceeds_eg23():
    m, _ = ct.load(MODEL)
    s3 = ct.spring_study(MODEL, 2)
    need = (s3["nospring"][7.0] + 12.5) * ct.MARGIN
    assert need > 2 * ct.RULE * ct.available(ct.NEMA23_EG23)


def test_j6_candidates(monkeypatch):
    """J6 선정은 NEMA17 + EG17-G20(확정). 정지 0.6 s에서는 소형 유성 PG14도 토크 70% 규칙을 통과한다(0.45 / 2.1 N·m).

    PG14를 안 쓰는 남은 이유는 토크가 아니다(D06-4 1-3): 백래시가 약 1°(60′)~3°로 판매처 표기가 상충하고 EG17-G20은 20′ 이하,
    허용 토크 3 N·m는 한 판매처(OZRobotics) 표기뿐이다. 정지 0.12 s였던 때는 토크로도 탈락했다.
    """
    names = {c[0]: c for c in ct.DRIVES["J6"]}
    assert not any("STS3215" in n for n in names)
    assert ct.DRIVES["J6"][0] == ct.NEMA17_EG17                 # 선정(1순위) 유지
    need = ct.analyze(MODEL)["design"][5]
    assert need == pytest.approx(0.407663, abs=1e-6)            # 7 kg·0.6 s·×1.35(v4 관성)
    assert ct.RULE * ct.available(ct.NEMA17_EG17) == pytest.approx(5.922)
    assert ct.RULE * ct.available(ct.NEMA17_PG14) == pytest.approx(2.1)
    assert need <= ct.RULE * ct.available(ct.NEMA17_EG17)
    assert need <= ct.RULE * ct.available(ct.NEMA17_PG14)       # PG14도 통과
    assert (ct.NEMA17_EG17[6], ct.NEMA17_PG14[6]) == (20, 60)   # 백래시 arcmin(PG14는 낮은 쪽 표기)
    monkeypatch.setattr(ct, "T_STOP", 0.12)                     # 이력: 앞 정지 시간(v3 관성에서는 PG14 탈락, v4에서는 97%로 여유 없음)
    old = ct.analyze(MODEL)["design"][5]
    assert old == pytest.approx(2.038096, abs=1e-6)             # v4 관성은 v3(2.256)보다 작아 0.12 s에서도 PG14 한도 2.1에 간신히 든다(97%)
    assert old < ct.RULE * ct.available(ct.NEMA17_PG14) < 1.05 * old


def test_power_estimate_within_psu(res):
    copper, mech = ct.power_estimate(res)
    assert copper + mech < ct.PSU_W
    assert (copper + mech) / ct.PSU_W > 0.5                    # 여유가 과장되지 않았는지(최악 가정)


def test_spring_study_j3_and_adjustable_preload():
    s2 = ct.spring_study(MODEL, 1)
    s3 = ct.spring_study(MODEL, 2)
    for s in (s2, s3):
        assert s["k"] > 0
        for kg in ct.PAYLOADS:
            fixed = max(abs(v) for v in s["fixed"][kg])
            assert s["matched"][kg] <= fixed + 1e-9            # springref를 조절하면 잔여가 줄어든다
            assert fixed < s["nospring"][kg]                   # 스프링이 없는 것보다 낫다
    # 모델에 달린 J2·J3 스프링 값은 --fit과 같아야 한다(링크 질량을 바꾸면 XML을 다시 맞춘다)
    m, _ = ct.load(MODEL)
    for name, s in (("j2_shoulder_pitch", s2), ("j3_elbow_pitch", s3)):
        j = m.joint(name).id
        assert m.jnt_stiffness[j] == pytest.approx(s["k"], abs=0.05), name
        assert m.qpos_spring[m.jnt_qposadr[j]] == pytest.approx(s["qref"], abs=0.005), name


def test_backlash_tip_error_budget():
    lev = ct.lever_mm(MODEL)
    tip = [20 / 60 * np.pi / 180 * lev[j] for j in range(5)]    # J1~J5, EG23-G20 20 arcmin
    assert sum(tip) < ct.R02_MM                                # 최악으로 더해도 R-02 15 mm 안
