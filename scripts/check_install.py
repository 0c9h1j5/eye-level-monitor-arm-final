"""설치 물리 값(순서는 2026-12-14 9단계로 대체됨, D06-5 v1.11; 앞 순서 2026-12-09: 전원 먼저 → 모니터 달기 → 나사로 균형. 아래 숫자는 순서와 무관)과 J2·J3 브레이크 + J2 가스 스프링 구성의 숫자.

사용: uv run python scripts/check_install.py
- 구성(2026-12-09 확정, 가스 스프링은 2026-12-14에 2개(A: J2·J3 공동, B: J2, D06-3 이상화 계산)로 대체됐고 2026-12-16부터 J2 보상 기구는 남은 과제라 아래 "J2 가스 + J3 코일" 숫자는 앞 구성의 값이다): J2·J3만 걸림형 브레이크(브레이크 모터 23HS30-2804D-B200, 출력 유지력 30 N·m), J2는 가스 스프링, J3은 지금 설계(코일 등가, 연구에서 필요 없다고 나옴). J4·J5는 브레이크 없음(처짐을 받아들임).
- 마찰은 0, 질량은 가정값. 제안 값(출하 자세 sit, 끝 멈춤, 설치 한도)은 확정 전.
"""
import numpy as np
import mujoco

import check_brake as cb
import check_hold as h
import check_torque as ct

KINDS = h.MIXED
BRAKE_J23 = {1: cb.out_rating(1, cb.BRAKE23[1]), 2: cb.out_rating(2, cb.BRAKE23[1])}
INSTALL_POSE = "sit"            # 출하 자세(제안): 화면 가운데 높이 1.20 m(책상 위 0.48 m), 손이 닿는 높이
P = ct.poses()
SIGMA = {3: 0.505, 4: 0.405, 0: 0.585, 1: 0.645, 2: 1.01, 5: 0.115}   # 토크 추정 잡음 표준편차 N·m(모델 trq_j 값, 한도의 5%)
GAS_PRICE_USD = (15.0, 75.0)    # 가스 스프링 한 개 값. 2026-12-14 결정은 2개(합 $30~$150). 확인 필요: Camloc 650 N 한 쌍 A$224.95(개당 약 A$112), 환율 가정 0.65
BASE_USD = cb.BASE_USD
KRW = cb.KRW
BUDGET = cb.BUDGET_MAN


def pose_net(j, setting, kg, pose):
    """그 자세에서 스프링이 받친 뒤 남는 토크(+면 위로 뜸)."""
    stiff = h.m.jnt_stiffness.copy()
    h.m.jnt_stiffness[:] = 0
    ct.set_payload(h.m, max(kg, 1e-4))
    tau = ct.needed_torque(h.m, h.d, P[pose])[j]
    h.m.jnt_stiffness[:] = stiff
    return tau + h.support("mixed", j, setting, P[pose][j])


def factory_setting():
    """출고 조임 = 2 kg 균형과 7 kg 균형 나사 위치의 가운데(어느 하중이든 남는 토크가 가장 작게)."""
    out = {}
    for j in (1, 2):
        lo, hi = (h.setting_for("mixed", j, kg, "mid") for kg in (2.0, ct.MAX_KG))
        out[j] = ((lo + hi) / 2, lo, hi)
    return out


def design_mixed(dm):
    """check_torque와 같은 설계 토크: J2는 가스(나사 = 진폭), J3은 코일(나사 = springref), 4곳에서 하중마다 다시 맞춘 상태."""
    m, d = ct.load(h.MODEL)
    cb.add_masses(m, dm)
    m.jnt_stiffness[:] = 0
    best = {}
    for kg in ct.PAYLOADS:
        ct.set_payload(m, kg)
        tg = {t: ct.needed_torque(m, d, P[t]) for t in ct.TARGETS}
        for j in (1, 2):
            q = np.array([P[t][j] for t in ct.TARGETS])
            t_ = np.array([tg[t][j] for t in ct.TARGETS])
            if KINDS[j] == "coil":
                k = h.K[j]
                c = q + t_ / k
                ref = (c.max() + c.min()) / 2
                best[kg, j] = np.abs(t_ + k * (q - ref)).max()
            else:
                f = h.gas_shape(q, *h.GAS[j])
                c = -t_ / f
                a = (c.max() + c.min()) / 2
                best[kg, j] = np.abs(t_ + a * f).max()
    ct.set_payload(m, ct.MAX_KG)
    static = np.max([np.abs(ct.needed_torque(m, d, P[t])) for t in ct.TARGETS], axis=0)
    for j in (1, 2):
        static[j] = best[ct.MAX_KG, j]
    inertia = np.zeros(6)
    for t in ct.TARGETS:
        d.qpos[:6] = P[t]
        mujoco.mj_forward(m, d)
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, M)
        inertia = np.maximum(inertia, np.diag(M)[:6])
    omega = 2 * np.ptp(np.array([P[t] for t in ct.TARGETS]), axis=0) / ct.T_MOVE
    stop = inertia * omega / ct.T_STOP
    return (static + stop) * ct.MARGIN, static


def j45_sag(kg, start, stops):
    """J2·J3 브레이크가 걸리고 J4·J5는 풀린 채 전원이 꺼졌을 때(6 s) 화면 높이 변화 mm, J4·J5 구른 각 deg, 지나는 자세의 최소 간격 mm."""
    kind_s = {j: h.setting_for("mixed", j, 4.5, "mid") for j in (1, 2)}
    saved = dict(h.STOPS)
    if not stops:
        for j in (3, 4):
            h.STOPS[j] = (-2.618, 2.618)
    try:
        _, low, path = h.unpowered_drop("mixed", kind_s, kg, start, brake=BRAKE_J23)
    finally:
        h.STOPS.clear()
        h.STOPS.update(saved)
    q0, q1 = path[0], path[-1]
    desk = 9e9
    for q in path:
        desk = min(desk, h.clearance(q))
    return low, np.degrees(q1[3] - q0[3]), np.degrees(q1[4] - q0[4]), desk


def main():
    print(f"== 1. 구성: J2 가스 스프링(r {h.GAS[1][0]:.2f}, q0 {h.GAS[1][1]:+.2f}), J3 코일 등가(그대로), J2·J3 브레이크 유지력 {BRAKE_J23[1]:.0f} N·m ==")
    fs = factory_setting()
    print(f"  J2 가스 진폭 A(= 힘 × 작용점) 2 kg 균형 {fs[1][1]:.0f} · 7 kg 균형 {fs[1][2]:.0f} N·m → 출고 {fs[1][0]:.0f} N·m. 작용점 0.12 m이면 힘 {fs[1][1] / 0.12:.0f}~{fs[1][2] / 0.12:.0f} N(출고 {fs[1][0] / 0.12:.0f} N)")
    print(f"  J3 springref 2 kg {fs[2][1]:+.2f} · 7 kg {fs[2][2]:+.2f} rad → 출고 {fs[2][0]:+.2f} rad(조절 범위 {abs(fs[2][2] - fs[2][1]):.1f} rad, 실물 구현 확인 필요)")
    print("  J3을 가스로 바꿔야 하나? 균형 후 J3 코일은 브레이크 판정 68%로 통과(가스 45%). 필요 없다. 코일 등가의 조절 범위가 넓은 문제(J3 springref -4.3~-11.7 rad)는 D06-4 1-4에 이미 있음")

    print("\n== 2. 출하 자세(sit)에서 모니터를 달 때 브레이크가 받는 토크 (출고 조임, 마찰 0) ==")
    for kg in (0.0, 2.0, 4.5, 7.0):
        v = [pose_net(j, fs[j][0], kg, INSTALL_POSE) for j in (1, 2)]
        rule = [abs(x) * ct.MARGIN / (ct.RULE * BRAKE_J23[j]) for x, j in zip(v, (1, 2))]
        print(f"  {kg:3.1f} kg: J2 {v[0]:+6.1f} N·m ({rule[0]:4.0%}) · J3 {v[1]:+6.1f} N·m ({rule[1]:4.0%})   (브레이크 70% 규칙 = ×1.35 ≤ 21.0)")
    box = max(np.abs(h.net("mixed", j, fs[j][0], kg)).max() for j in (1, 2) for kg in (0.0, 2.0, 7.0))
    print(f"  (끝 멈춤 상자 전체 최대 {box:.1f} N·m: 상자 모서리는 손이 안 닿는 자세라 참고)")

    print("\n  자세별로 보면 (같은 출고 조임에서 0 kg ~ 7 kg 사이 브레이크가 받는 J2·J3 토크, 70% 규칙 = ×1.35 ≤ 21.0 → 15.6 N·m):")
    for pose in ct.TARGETS:
        row = []
        for j in (1, 2):
            v0, v7 = pose_net(j, fs[j][0], 0.0, pose), pose_net(j, fs[j][0], 7.0, pose)
            row.append(f"J{j + 1} {v0:+5.1f} ~ {v7:+5.1f} (최대 {max(abs(v0), abs(v7)) * ct.MARGIN / (ct.RULE * BRAKE_J23[j]):.0%})")
        print(f"    {pose:8s} " + " · ".join(row))

    print("\n== 3. 전원 켠 직후 모니터 감지(J4·J5 출력축 토크 추정 변화) ==")
    for pose in ct.TARGETS:
        rows = []
        for kg in (0.0, 2.0, 7.0):
            stiff = h.m.jnt_stiffness.copy()
            h.m.jnt_stiffness[:] = 0
            ct.set_payload(h.m, max(kg, 1e-4))
            tau = ct.needed_torque(h.m, h.d, P[pose])
            h.m.jnt_stiffness[:] = stiff
            rows.append(tau)
        d2 = rows[1][[3, 4]] - rows[0][[3, 4]]
        d7 = rows[2][[3, 4]] - rows[0][[3, 4]]
        snr2 = np.sqrt(np.sum((d2 / [SIGMA[3], SIGMA[4]]) ** 2))
        n = 5
        print(f"  {pose:8s} 팔만 J4 {rows[0][3]:+5.2f} J5 {rows[0][4]:+5.2f} · 2 kg 변화 J4 {d2[0]:+5.2f} J5 {d2[1]:+5.2f} · 7 kg 변화 J4 {d7[0]:+5.2f} J5 {d7[1]:+5.2f} N·m · 2 kg 신호/잡음 1회 {snr2:.1f}, 0.5 s 평균(5회) {snr2 * np.sqrt(n):.1f}")
    print("  잡음 표준편차는 모델 trq_j4 0.505·trq_j5 0.405 N·m(한도의 5%, ±15% 잠정). 무게 추정 오차(2 kg, 5회 평균) J4 기준 "
          f"{SIGMA[3] / np.sqrt(5) / ((P and 1.0) and abs((ct.needed_torque(h.m, h.d, P[INSTALL_POSE])[3]) or 1.0)):.2f} kg는 아래 참고")
    stiff = h.m.jnt_stiffness.copy()
    h.m.jnt_stiffness[:] = 0
    per = {}
    for kg in (0.0, 7.0):
        ct.set_payload(h.m, max(kg, 1e-4))
        per[kg] = ct.needed_torque(h.m, h.d, P[INSTALL_POSE])
    h.m.jnt_stiffness[:] = stiff
    for j, nm in ((3, "J4"), (4, "J5")):
        slope = (per[7.0][j] - per[0.0][j]) / 7.0
        print(f"  {INSTALL_POSE} {nm}: kg당 {slope:+.2f} N·m → 무게 추정 오차(1σ, 5회 평균) {SIGMA[j] / np.sqrt(5) / abs(slope):.2f} kg")

    print("\n== 4. 설치 중 한도·끼임 (J2·J3는 브레이크가 잠그고 움직이지 않음) ==")
    lev = h.LEVER
    for j, name, frac in ((0, "J1", 0.2), (5, "J6", 0.2)):
        lim = frac * [11.7, 12.9, 20.2, 10.1, 8.1, 2.3][j]
        print(f"  {name} 설치 한도 {frac:.0%} = {lim:.2f} N·m → 화면 가운데에서 {lim / max(lev[j], 0.05):.0f} N 이하로 밀면 밀림(관절 → 가운데 거리 {lev[j] * 1000:.0f} mm, J6은 0.05 m로 계산)")
    for j, name in ((3, "J4"), (4, "J5")):
        need = max(abs(per[7.0][j]), 1.0)
        print(f"  {name} 모니터 7 kg를 받으려면 {abs(per[7.0][j]):.1f} N·m(설계 한도 {[11.7, 12.9, 20.2, 10.1, 8.1, 2.3][j]:.1f}). 감지 전에는 1.0 N·m로 제한 → 화면 가운데에서 {1.0 / lev[j]:.0f} N")
    print("  모니터를 놓았는데 한도가 아직 1.0 N·m일 때(감지 전) J4가 구른 각, 7 kg·sit:")
    inertia = {}
    stiff = h.m.jnt_stiffness.copy()
    h.m.jnt_stiffness[:] = 0
    ct.set_payload(h.m, 7.0)
    h.d.qpos[:6] = P[INSTALL_POSE]
    mujoco.mj_forward(h.m, h.d)
    M = np.zeros((h.m.nv, h.m.nv))
    mujoco.mj_fullM(h.m, h.d, M)
    h.m.jnt_stiffness[:] = stiff
    for j, name in ((3, "J4"), (4, "J5")):
        I = M[j, j]
        net = abs(per[7.0][j]) - 1.0
        for t in (0.05, 0.2, 0.5):
            print(f"    {name}: 관성 {I:.3f} kg·m², 순 토크 {net:.1f} N·m → {t:.1f} s 뒤 {np.degrees(0.5 * net / I * t * t):.0f}°")
    print("  브레이크 탐침(균형 읽기): J2 가운데 조임 7 kg 기준 50 ms 풀면 화면 약 1.7 mm 처짐(걸림 시간 가정, D06-4 1-6)")

    print("\n== 5. J4·J5 브레이크 없음: 전원이 꺼졌을 때 처짐(J2·J3 브레이크 걸림, 6 s) ==")
    print("  끝 멈춤 있음(제안: J4 -1.65~-1.45, J5 -0.60~+0.22 rad) / 없음(±150°). 화면 높이 변화 mm · J4 · J5 구른 각 deg · 최소 간격 책상 mm")
    for stops in (True, False):
        for kg in (2.0, 7.0):
            worst = None
            for st in ct.TARGETS:
                r = j45_sag(kg, st, stops)
                key = r[0] - 0.01 * abs(r[1]) - 0.01 * abs(r[2])
                if worst is None or key < worst[0]:
                    worst = (key, st, r)
            _, st, r = worst
            print(f"  끝 멈춤 {'있음' if stops else '없음'} {kg:.0f} kg (최악 시작 {st}): 화면 {r[0]:+6.1f} mm · J4 {r[1]:+6.1f}° · J5 {r[2]:+6.1f}° · 책상 간격 {r[3]:.0f} mm")

    print(f"\n== 6. 설계 토크(check_torque와 같은 방식, 7 kg·{ct.T_STOP} s·×1.35): J2 가스 + J3 코일 + J2·J3 브레이크 질량 ==")
    lim = ct.RULE * ct.available(ct.NEMA23_EG23)
    base, _ = design_mixed({})
    withb, _ = design_mixed({1: cb.BRAKE23[3], 2: cb.BRAKE23[3]})
    print("  브레이크 없음 " + " ".join(f"{cb.JN[j]} {base[j]:5.2f}" for j in range(6)))
    print("  J2·J3 브레이크 " + " ".join(f"{cb.JN[j]} {withb[j]:5.2f}({withb[j] / (ct.RULE * ct.available(ct.NEMA23_EG23 if j < 5 else ct.NEMA17_EG17)):.0%})" for j in range(6)) + f"   (J2·J3 질량 +{2 * cb.BRAKE23[3]:.2f} kg)")
    print(f"  모델 구동기 한도 {' / '.join(f'{v:.1f}' for v in ct.analyze(h.MODEL)['forcerange'])}")

    print("\n== 7. BOM (부품 80만 원 상한, 환율 1,335) ==")
    add_b = 2 * cb.BRAKE23[2]
    for lab, g in (("가스 스프링 2개 낮음", 2 * GAS_PRICE_USD[0]), ("가스 스프링 2개 높음", 2 * GAS_PRICE_USD[1])):
        for bi, bn in enumerate(("BOM 낮음 75.0만", "BOM 높음 83.3만")):
            tot = (BASE_USD[bi] + add_b + g) * KRW / 1e4
            print(f"  브레이크 모터 2개 +${add_b:.2f} + {lab} ${g:.0f}: {bn} → {tot:.1f}만 ({tot - BUDGET:+.1f}만)")
    print(f"  브레이크만(가스 제외): BOM 낮음 {(BASE_USD[0] + add_b) * KRW / 1e4:.1f}만({(BASE_USD[0] + add_b) * KRW / 1e4 - BUDGET:+.1f}), 높음 {(BASE_USD[1] + add_b) * KRW / 1e4:.1f}만({(BASE_USD[1] + add_b) * KRW / 1e4 - BUDGET:+.1f})")
    watts = sum(ct.power_estimate(ct.analyze(h.MODEL))) + 2 * ct.BRAKE_W
    print(f"  전원: {watts:.2f} W / {ct.PSU_W:.0f} W = {watts / ct.PSU_W:.1%}(브레이크 2개 {ct.BRAKE_W} W, GST220A24-R7B, 구동기 효율·동시 피크 확인 전)")


if __name__ == "__main__":
    main()
