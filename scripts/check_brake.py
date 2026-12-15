"""전원이 꺼지면 걸리는 브레이크 검토(2026-12-09 선택: "investigate a power-off brake"). 브레이크 제안, 확정 전.

사용: uv run python scripts/check_brake.py
1. 관절마다 걸어야 하는 토크: 끝 멈춤 상자(check_hold.STOPS) 안에서 2~7 kg, 균형 맞춘 뒤(코일·가스), 앞 출고 조임(가운데)에서 맞추기 전.
   설계 유지 토크 = 정적 최댓값 × MARGIN(1.35), 판정 = 설계 유지 토크 ≤ 0.7 × 출력축 유지력(브레이크 × 감속비 × 효율, 감속기 최대 허용 토크로 상한). 같은 70% 규칙.
2. 브레이크 질량(모터 총중량 차이)을 모델에 더해 check_torque와 같은 방식으로 설계 토크를 다시 구한다(J2·J3 스프링 강성은 그대로, springref만 다시 맞춤).
3. BOM 합계(80만 원 상한), 전원, 걸리는 순간 처짐, 브레이크가 걸린 채 놓았을 때의 처짐(check_hold --brake).
브레이크 모터 가격·사양은 StepperOnline 검색 결과(2026-12-09)이고 확인 안 된 칸은 None으로 둔다(확인 필요).
"""
import numpy as np
import mujoco

import check_hold as h
import check_torque as ct

MODEL = h.MODEL
# (이름, 브레이크 정지 토크 N·m(모터축), 모터 대비 가격 차이 USD, 모터 총중량 차이 kg, 브레이크 전력 W, 비고)
# 23HS30-2804D-B200: 1.9 N·m, 2.8 A(지금 모터·드라이버와 같은 전류), 브레이크 마찰 토크 2.0 N·m, $43.60, 총중량 1.55 kg(지금 23HS30-2694S $18.92, 1.20 kg).
# 브레이크 전압·전력은 이 모델 쪽에서 못 찾았다(같은 회사 23HS30-5004D-B280은 24 V·4.5 W·280 N·cm·$40.90 이지만 정격 전류가 달라 확인 필요).
BRAKE23 = ("NEMA23 브레이크 모터 23HS30-2804D-B200", 2.0, 43.60 - 18.92, 1.55 - 1.20, 4.5, "전압·전력 확인 필요(4.5 W는 B280 값)")
# 17HS16-2004D-B025: 0.45 N·m, 브레이크 0.25 N·m, $46.30. 지금 J6 모터 17HS19-1684S $10.44(0.59가 아니라 사양 다름, 확인 필요). 총중량 차이 확인 안 됨 → 0.15 kg 가정.
BRAKE17 = ("NEMA17 브레이크 모터 17HS16-2004D-B025", 0.25, 46.30 - 10.44, 0.15, 5.0, "총중량 차이는 가정, 전력 확인 필요")
STANDALONE23 = ("단품 브레이크 SWB-03(뒷축)", 2.0, 32.67, 0.35, 4.5, "뒷축 있는 모터 가격·단품 질량·전력 확인 필요(질량은 모터 값을 빌림)")
RATIO, EFF = 20, 0.94
GEAR_MAX = {1: 30.0, 2: 30.0, 3: 30.0, 4: 30.0, 5: 12.0}      # N·m. EG23-G20 30, EG17-G20 12(판매처 표기)
BODY = {1: ("j1_link", (0, 0, 0.115)), 2: ("j2_link", (0, 0, 0.385)), 3: ("j3_link", (0, 0, 0.302)),
        4: ("j4_wrist", (0, 0, 0)), 5: ("j5_wrist", (0, -0.04, 0.06))}   # 그 관절의 모터가 달린 몸과 위치(외형 4차 링크 길이: 어깨 0.115·위팔 0.385·아래팔 0.302 m. J1은 고정부라 토크에 영향 없음)
BASE_USD = (562.02, 623.62)    # D06-4 4절 낮음·높음(뒤 ToF 제외 뒤 현행, 2026-12-15). 옛 579.71·646.57(77.4만·86.3만)은 제외 전
KRW = 1335
BUDGET_MAN = 80.0
PSU_W = ct.PSU_W
JN = ["J1", "J2", "J3", "J4", "J5", "J6"]


def out_rating(j, brake_nm):
    """출력축에서 걸어 줄 수 있는 토크 = min(브레이크 × 감속비 × 효율, 감속기 최대 허용)."""
    return min(brake_nm * RATIO * EFF, GEAR_MAX[j])


def required():
    """관절마다 정적으로 걸어야 하는 최대 토크(N·m)와 어느 경우인지."""
    out = {j: {} for j in range(1, 5)}
    for kind in ("coil", "gas"):
        for j in (1, 2):
            out[j][f"균형 맞춘 뒤({'코일' if kind == 'coil' else '가스'})"] = max(
                np.abs(h.net(kind, j, h.setting_for(kind, j, kg, "mid"), kg)).max() for kg in (2.0, 4.5, 7.0))
            out[j][f"맞추기 전 가운데 조임({'코일' if kind == 'coil' else '가스'})"] = max(
                np.abs(h.net(kind, j, h.setting_for(kind, j, 4.5, "mid"), kg)).max() for kg in (2.0, 7.0))
    for j in (3, 4):
        out[j]["스프링 없음(2~7 kg)"] = max(np.abs(h.TG[kg][:, j]).max() for kg in (2.0, 7.0))
    return out


def add_masses(m, dm):
    """관절별 브레이크 질량을 모터 자리에 점질량으로 더한다(관성은 평행축 근사)."""
    for j, kg in dm.items():
        if kg <= 0 or j not in BODY:
            continue
        b = m.body(BODY[j][0]).id
        p = np.array(BODY[j][1], dtype=float)
        M, c = m.body_mass[b], m.body_ipos[b].copy()
        Mn = M + kg
        cn = (M * c + kg * p) / Mn
        shift = M * np.sum((c - cn) ** 2) + kg * np.sum((p - cn) ** 2)
        m.body_mass[b] = Mn
        m.body_ipos[b] = cn
        m.body_inertia[b] = m.body_inertia[b] + shift
    mujoco.mj_setConst(m, mujoco.MjData(m))


def design(dm):
    """ct.analyze와 같은 설계 토크. 스프링 강성은 XML 값 그대로, springref만 하중마다 다시 맞춘 상태."""
    m, d = ct.load(MODEL)
    add_masses(m, dm)
    P = ct.poses()
    k = {j: float(m.jnt_stiffness[j]) for j in (1, 2)}
    stiff = m.jnt_stiffness.copy()
    m.jnt_stiffness[:] = 0
    refs = {}
    for kg in ct.PAYLOADS:
        ct.set_payload(m, kg)
        for j in (1, 2):
            c = np.array([P[t][j] + ct.needed_torque(m, d, P[t])[j] / k[j] for t in ct.TARGETS])
            refs[kg, j] = (c.max() + c.min()) / 2
    m.jnt_stiffness[:] = stiff
    ct.set_payload(m, ct.MAX_KG)
    for j in (1, 2):
        m.qpos_spring[m.jnt_qposadr[j]] = refs[ct.MAX_KG, j]
    static_top = np.max([np.abs(ct.needed_torque(m, d, P[t])) for t in ct.TARGETS], axis=0)
    inertia = np.zeros(6)
    for t in ct.TARGETS:
        d.qpos[:6] = P[t]
        mujoco.mj_forward(m, d)
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, M)
        inertia = np.maximum(inertia, np.diag(M)[:6])
    omega = 2 * np.ptp(np.array([P[t] for t in ct.TARGETS]), axis=0) / ct.T_MOVE
    stop = inertia * omega / ct.T_STOP
    return {"design": (static_top + stop) * ct.MARGIN, "static": static_top, "stop": stop, "inertia": inertia, "omega": omega,
            "mass": float(sum(m.body_mass[m.body(n).id] for n in ("arm_base", "j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist", "monitor_mount")))}


def max_extra(js, limit_ratio=1.0):
    """J4·J5(등) 브레이크에 허용되는 관절당 추가 질량(kg): J3 설계 토크가 70% 한도에 닿는 값."""
    lim = ct.RULE * ct.available(ct.NEMA23_EG23)
    lo, hi = 0.0, 1.0
    for _ in range(25):
        mid = (lo + hi) / 2
        if design({j: mid for j in js})["design"][2] <= lim * limit_ratio:
            lo = mid
        else:
            hi = mid
    return lo


def main():
    lim23 = ct.RULE * ct.available(ct.NEMA23_EG23)
    print("== 1. 관절마다 걸어야 하는 토크 (끝 멈춤 상자 안, N·m) ==")
    req = required()
    name, bnm, *_ = BRAKE23
    for j in (1, 2, 3, 4):
        rate = out_rating(j, bnm)
        for case, v in req[j].items():
            ok = v * ct.MARGIN <= ct.RULE * rate
            print(f"  {JN[j]} {case}: 정적 {v:5.1f} → ×{ct.MARGIN} = {v * ct.MARGIN:5.1f} / (0.7 × 유지력 {rate:.1f} = {ct.RULE * rate:.1f}) = {v * ct.MARGIN / (ct.RULE * rate):4.0%} {'통과' if ok else '초과'}")
    print(f"  J1·J6: 세로축·화면 법선축이라 중력 토크 J1 {np.abs(h.TG[7.0][:, 0]).max():.2f}, J6 {np.abs(h.TG[7.0][:, 5]).max():.2f} N·m(마찰 0이면 안 처짐, 브레이크는 선택)")
    print(f"  출력축 유지력 = min({bnm} N·m × {RATIO} × {EFF} = {bnm * RATIO * EFF:.1f}, 감속기 최대 허용 {GEAR_MAX[1]:.0f}) = {out_rating(1, bnm):.0f} N·m(감속기 한도가 먼저)")

    print(f"\n== 2. 브레이크 질량이 구동 설계 토크에 주는 영향 (7 kg·{ct.T_STOP} s·×1.35, 70% 한도 21.0) ==")
    base = design({})
    print("  브레이크 없음      " + " ".join(f"{JN[j]} {base['design'][j]:5.2f}({base['design'][j] / (ct.RULE * ct.available(ct.NEMA23_EG23 if j < 5 else ct.NEMA17_EG17)):.0%})" for j in range(6)) + f"  팔 질량 {base['mass'] - 7.0:.2f} kg(모니터 7 kg 제외)")
    dk = BRAKE23[3]
    cases = [("J2만", {1: dk}), ("J2·J3", {1: dk, 2: dk}), ("J2~J4", {1: dk, 2: dk, 3: dk}), ("J2~J5", {1: dk, 2: dk, 3: dk, 4: dk}),
             ("J1~J5(J1은 고정부)", {0: dk, 1: dk, 2: dk, 3: dk, 4: dk}), ("J2~J5 + J6(NEMA17)", {1: dk, 2: dk, 3: dk, 4: dk, 5: BRAKE17[3]})]
    for title, dm in cases:
        r = design(dm)
        print(f"  {title:18s} " + " ".join(f"{JN[j]} {r['design'][j]:5.2f}({r['design'][j] / (ct.RULE * ct.available(ct.NEMA23_EG23 if j < 5 else ct.NEMA17_EG17)):.0%})" for j in range(6)) + f"  팔 질량 {r['mass'] - 7.0:.2f} kg")
    print(f"  J3이 70% 한도에 닿는 J4·J5 브레이크 질량: 관절당 {max_extra([3, 4]):.3f} kg(두 관절 합 {2 * max_extra([3, 4]):.3f} kg), J2·J3·J4·J5 모두 같은 질량이면 관절당 {max_extra([1, 2, 3, 4]):.3f} kg (1.000은 탐색 상한: 그 안에서는 한도에 안 닿음)")

    print("\n== 3. BOM 합계(부품 80만 원 상한) ==")
    for title, js, spec in (("J2~J5 브레이크 모터", 4, BRAKE23), ("J1~J5 브레이크 모터", 5, BRAKE23), ("J2~J5 단품 브레이크", 4, STANDALONE23)):
        add = js * spec[2]
        row = []
        for base_usd in BASE_USD:
            tot = (base_usd + add) * KRW / 1e4
            row.append(f"{tot:.1f}만(상한 대비 {tot - BUDGET_MAN:+.1f}만)")
        print(f"  {title}: +USD {add:.2f} = +{add * KRW / 1e4:.1f}만 → 낮음 {row[0]} · 높음 {row[1]}")
    add6 = 5 * BRAKE23[2] + BRAKE17[2]
    print(f"  J1~J6 모두: +USD {add6:.2f} = +{add6 * KRW / 1e4:.1f}만 → 낮음 {(BASE_USD[0] + add6) * KRW / 1e4:.1f}만")
    print("  기존 BOM 합계(낮음 75.0만·높음 83.3만)에 배송·관세·구동기 쪽 브레이크 스위치 부품은 없음(확인 필요)")

    print("\n== 4. 전원 ==")
    r = design({})
    copper, mech = ct.power_estimate({"static_top": r["static"], "stop": r["stop"], "omega": r["omega"]})
    for n, w in (("J2~J5", 4 * BRAKE23[4]), ("J1~J5", 5 * BRAKE23[4]), ("J1~J6", 5 * BRAKE23[4] + BRAKE17[4])):
        tot = copper + mech + w
        print(f"  브레이크 {n} 모두 풀린 최악: {copper:.0f} + {mech:.0f} + 브레이크 {w:.1f} W = {tot:.0f} W / {PSU_W} W = {tot / PSU_W:.0%}")

    print("\n== 5. 걸리는 순간 처짐(전원 끊김: 모터 힘이 사라지고 브레이크가 걸리기까지) ==")
    rr = design({})
    for j, nm in ((1, "J2"), (2, "J3")):
        for kind in ("coil", "gas"):
            tau = max(np.abs(h.net(kind, j, h.setting_for(kind, j, kg, "mid"), kg)).max() for kg in (2.0, 7.0))
            alpha = tau / rr["inertia"][j]
            row = " · ".join(f"{t * 1000:.0f} ms → {0.5 * alpha * t * t * h.LEVER[j] * 1000:.1f} mm" for t in (0.02, 0.05, 0.1))
            print(f"  {nm} {kind}: 남는 토크 {tau:.1f} N·m, 관성 {rr['inertia'][j]:.2f} kg·m² → 각가속도 {alpha:.1f} rad/s², 화면 처짐 {row}")
    print("  브레이크 걸림 시간은 못 찾았다(확인 필요). 위 20·50·100 ms는 가정.")
    lever = h.LEVER
    print("  기어 백래시로 걸린 뒤 더 밀리는 양(최대 20′ = 0.33°): " + " · ".join(
        f"{JN[j]} {np.radians(20 / 60) * lever[j] * 1000:.1f} mm" for j in (1, 2, 3, 4)))
    # S0 탐침: 가운데 조임 7 kg 코일에서 J2는 모터 한도(12.9)로 못 버틴다 → 브레이크를 잠깐 풀면 처지는 정도
    need = max(np.abs(h.net("coil", 1, h.setting_for("coil", 1, 4.5, "mid"), 7.0)).max(), 0)
    lim = 12.9
    alpha = (need - lim) / rr["inertia"][1]
    print(f"  S0 탐침: 가운데 조임 7 kg 코일 J2는 {need:.1f} N·m가 필요한데 모터 한도 {lim} N·m라 {need - lim:.1f} N·m가 모자란다 → 브레이크를 50 ms 풀면 화면 약 {0.5 * alpha * 0.05 ** 2 * lever[1] * 1000:.1f} mm 처짐(걸림 시간 가정)")
    print("  브레이크만으로 서는 시간(전원 차단·비상정지 하드웨어 경로, 최대 각속도에서): " + " · ".join(
        f"{JN[j]} {rr['inertia'][j] * rr['omega'][j] / out_rating(j, bnm) * 1000:.1f} ms" for j in (1, 2, 3, 4)) + f" (유지력 {out_rating(1, bnm):.0f} N·m 한계의 충격 토크, 감속기 허용 30 N·m와 같음: 확인 필요)")

    print("\n== 6. 걸린 채 놓았을 때(구동 끔, 6 s, 목표 5곳에서 놓은 최저 화면 높이 변화 mm / J6 구르는 각 deg) ==")
    j25 = {j: out_rating(j, bnm) for j in (1, 2, 3, 4)}
    j26 = {**j25, 5: out_rating(5, BRAKE17[1])}
    for kind in ("coil", "gas"):
        for title, kgset, kgs in (("균형 맞춘 뒤", None, (2.0, 7.0)), ("앞 출고 가운데 조임(맞추기 전)", 4.5, (2.0, 7.0))):
            for kg in kgs:
                s2 = {j: h.setting_for(kind, j, kgset or kg, "mid") for j in (1, 2)}
                cells = []
                for lab, br in (("브레이크 없음", None), ("J2~J5", j25), ("J2~J6", j26)):
                    worst, roll = 0.0, 0.0
                    for st in ct.TARGETS:
                        _, low, path = h.unpowered_drop(kind, s2, kg, st, brake=br)
                        worst = min(worst, low)
                        roll = max(roll, abs(np.degrees(path[-1][5] - path[0][5])))
                    cells.append(f"{lab} {worst:+6.1f} / {roll:3.0f}°")
                print(f"  {kind} {title} {kg:.0f} kg: " + " · ".join(cells))
    weak = {j: 0.7 * v for j, v in j25.items()}
    s2 = {j: h.setting_for("coil", j, 4.5, "mid") for j in (1, 2)}
    print(f"  참고: 가운데 조임 7 kg 코일, 유지력을 70%(21 N·m)로 줄이면 최저 {min(h.unpowered_drop('coil', s2, 7.0, st, brake=weak)[1] for st in ct.TARGETS):+.0f} mm(목표 5곳에서 놓으면 21 N·m도 충분했다. 상자 모서리의 27.5 N·m는 이 시험에 없음)")
    print("  브레이크가 풀린 채 고장나면(풀린 채 고착·구동기 스위치 단락) '브레이크 없음' 줄과 같다.")


if __name__ == "__main__":
    main()
