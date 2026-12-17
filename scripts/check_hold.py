"""전원이 꺼졌을 때 스프링·가스 스프링·끝 멈춤만으로 모니터가 떨어지지 않는지 본다(2026-12-09: "hydraulic or spring must hold it").

사용: uv run python scripts/check_hold.py
- 감속기·모터·관절의 마찰은 넣지 않는다(측정 안 함). 점성 감쇠는 도착 위치를 바꾸지 않는다.
- 끝 멈춤(STOPS, 제안): J2·J3·J4·J5의 기계식 범위. J1은 세로축이라 중력 토크가 없고 J6은 0.1 N·m 미만이다.
- 코일 스프링 등가: 지금 모델의 선형 스프링(stiffness 그대로, 나사 = springref).
- 가스 스프링 등가: 링크 두 점을 잇는 일정 힘 지지대. 토크 = A·sin(q−q0)/√(1+r²−2r·cos(q−q0)), r·q0는 4.5 kg에 맞추고 나사 = A(작용점 이동의 근사). 힘의 행정별 변화는 넣지 않는다.
- 남는 토크(net) = 가만히 잡으려면 밖에서 줘야 하는 토크. +면 위로 뜨는 힘(손이 눌러야 함), −면 처지는 힘(손이 받쳐야 함).
"""
import numpy as np
import mujoco

import check_torque as ct
from check_reach import Reach

MODEL = str(ct.ROOT / "models/monitor_arm_v4.xml")
# 제안 끝 멈춤(rad): 외형 4차 다섯 자세(overrides.json)를 덮고 약 0.1 rad 여유(v3 때와 같은 규칙, 값은 4차 자세로 다시 잡음).
# 0자세(팔을 곧게 선 기준 자세, J3 0°)는 이 상자 밖이다: 0자세→앉기 전환은 스프링이 받치는 상자 밖에서 시작하므로 전원이 꺼진 채 쉬는 자세로 쓰지 않는다
STOPS = {1: (-1.56, 0.28), 2: (0.44, 2.39), 3: (-0.21, 1.17), 4: (-1.13, -0.02)}
LOADS = (0.0, 2.0, 4.5, ct.MAX_KG)
R_MIN = 0.3     # 가스 스프링 작용점 비율 a/b의 하한(0.05는 사인 곡선에 가까운 비현실 값. J2는 r 0.05~0.5에서 잔여가 같다)
G2, G3, G5 = np.linspace(*STOPS[1], 7), np.linspace(*STOPS[2], 13), np.linspace(*STOPS[4], 5)

m, d = ct.load(MODEL)
K = {j: float(m.jnt_stiffness[j]) for j in (1, 2)}
LEVER = ct.lever_mm(MODEL) / 1000
SIT = ct.poses()["sit"]


def grid():
    """끝 멈춤 상자 안의 자세(J1·J4·J6은 sit 값)."""
    for a in G2:
        for b in G3:
            for c in G5:
                q = SIT.copy()
                q[1], q[2], q[4] = a, b, c
                yield q


def gravity(kg):
    """스프링 없이 필요한 정적 토크(상자 전체)."""
    stiff = m.jnt_stiffness.copy()
    m.jnt_stiffness[:] = 0
    ct.set_payload(m, max(kg, 1e-4))
    out = np.array([ct.needed_torque(m, d, q) for q in grid()])
    m.jnt_stiffness[:] = stiff
    return out


Q = np.array(list(grid()))
TG = {kg: gravity(kg) for kg in LOADS}


def gas_shape(q, r, q0):
    th = q - q0
    return np.sin(th) / np.sqrt(1 + r * r - 2 * r * np.cos(th))


def fit_gas(j):
    best = None
    for r in np.linspace(R_MIN, 0.95, int(round((0.95 - R_MIN) * 100)) + 1):
        for q0 in np.linspace(-3.0, 0.1, 156):
            f = gas_shape(Q[:, j], r, q0)
            if f.min() <= 0.02:
                continue
            ratio = -TG[4.5][:, j] / f
            a = (ratio.max() + ratio.min()) / 2
            err = np.max(np.abs(TG[4.5][:, j] + a * f))
            if best is None or err < best[0]:
                best = (err, r, q0)
    return best[1], best[2]


GAS = {j: fit_gas(j) for j in (1, 2)}
MIXED = {1: "gas", 2: "coil"}   # 2026-12-09 구성(J2 가스 스프링, J3 코일 등가). 2026-12-14에 가스 스프링 2개(A: J2·J3, B: J2, D06-3 이상화 계산)로 대체됐고 이 값은 앞 구성의 이력이다. J2 보상 기구는 2026-12-16부터 남은 과제


def support(kind, j, setting, q):
    """스프링이 위로 떠받치는 토크(+). kind: coil·gas·mixed(J2 가스, J3 코일)."""
    kind = MIXED[j] if kind == "mixed" else kind
    if kind == "coil":
        return K[j] * (q - setting)
    return setting * gas_shape(q, *GAS[j])


def setting_for(kind, j, kg, mode):
    """나사 위치. mode: 'mid' = 남는 토크가 ±로 같게(균형), 'up' = 상자 어디서도 처지지 않게(위로 뜸 쪽)."""
    kind = MIXED[j] if kind == "mixed" else kind
    tg, q = TG[kg][:, j], Q[:, j]
    c = q + tg / K[j] if kind == "coil" else -tg / gas_shape(q, *GAS[j])   # 각 자세에서 딱 맞는 나사 위치
    if mode == "mid":
        return float((c.max() + c.min()) / 2)
    return float(c.min() if kind == "coil" else c.max())


def net(kind, j, setting, kg):
    return TG[kg][:, j] + support(kind, j, setting, Q[:, j])


def stop_torque():
    return ct.analyze(MODEL)["stop"]


def motor_design(kind, j, setting, kg, stop):
    """목표 5곳에서 모터가 내야 하는 설계 토크."""
    P = ct.poses()
    stiff = m.jnt_stiffness.copy()
    m.jnt_stiffness[:] = 0
    ct.set_payload(m, kg)
    v = max(abs(ct.needed_torque(m, d, P[k])[j] + support(kind, j, setting, P[k][j])) for k in ct.TARGETS)
    m.jnt_stiffness[:] = stiff
    return (v + stop[j]) * ct.MARGIN


def unpowered_drop(kind, settings, kg, start, secs=6.0, brake=None):
    """구동기를 끄고 끝 멈춤 안에서 놓았을 때 화면 가운데 높이 변화(mm, −가 낙하).
    brake: {관절 번호: 출력축 유지 토크 N·m}. 주면 그 관절을 그 한도까지 붙잡는 걸린 브레이크(제안)를 둔다."""
    mm, dd = ct.load(MODEL)
    ct.set_payload(mm, kg if kg > 0 else 1e-4)
    if brake:
        # 걸린 브레이크 = 출력 한계가 유지력인 아주 뻣뻣한 위치 고정(슬립 전까지 안 움직임, 넘으면 미끄러짐). 마른 마찰 제약은 무르게 풀려 천천히 흘러서 쓰지 않는다.
        mm.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        for j in range(6):
            kp, kv, fr = (2e4, 2e3, brake[j]) if j in brake else (0.0, 0.0, 0.0)
            mm.actuator_gainprm[j, 0] = kp
            mm.actuator_biasprm[j, :3] = (0.0, -kp, -kv)
            mm.actuator_forcerange[j] = (-fr, fr)
            mm.actuator_forcelimited[j] = 1
    else:
        mm.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ACTUATION
    mm.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    mm.dof_frictionloss[:] = 0
    mm.jnt_stiffness[:] = 0
    for j, (lo, hi) in STOPS.items():
        mm.jnt_range[j] = (lo, hi)
    q0 = ct.poses()[start]
    dd.qpos[:6] = q0
    dd.ctrl[:6] = q0
    mujoco.mj_forward(mm, dd)
    sid = mm.site("monitor_screen_center").id
    z0, zmin = dd.site_xpos[sid][2], dd.site_xpos[sid][2]
    path = []
    for n in range(int(secs / mm.opt.timestep)):
        if n % 100 == 0:
            path.append(dd.qpos[:6].copy())
        dd.qfrc_applied[:] = 0
        for j in (1, 2):
            dd.qfrc_applied[j] = -support(kind, j, settings[j], dd.qpos[j])
        mujoco.mj_step(mm, dd)
        zmin = min(zmin, dd.site_xpos[sid][2])
    return (dd.site_xpos[sid][2] - z0) * 1000, (zmin - z0) * 1000, path + [dd.qpos[:6].copy()]


_REACH = Reach(ct.ROOT / "models/monitor_arm_v4.xml")


def clearance(q):
    """그 자세의 간격(mm): 책상·물건."""
    r = _REACH
    r.set_person("sit")
    r.d.qpos[:6] = q
    mujoco.mj_forward(r.m, r.d)
    return 1000 * min(mujoco.mj_geomDistance(r.m, r.d, i, j, 1.0, None) for i in r.moving for j in r.under_mon)


def rest_report(kind, settings):
    """놓은 뒤 6 s 동안(접촉 끔) 지나는 자세의 최소 간격. 2·7 kg, 목표 5곳에서 놓음."""
    worst = 9e9
    for kg in (2.0, 7.0):
        for start in ct.TARGETS:
            for q in unpowered_drop(kind, settings, kg, start)[2]:
                worst = min(worst, clearance(q))
    return worst


def main():
    stop = stop_torque()
    print("끝 멈춤(rad) " + " · ".join(f"J{j + 1} {lo:+.2f}~{hi:+.2f}" for j, (lo, hi) in STOPS.items()))
    for j, name in ((3, "J4"), (4, "J5")):
        v = np.concatenate([TG[kg][:, j] for kg in (2.0, 7.0)])
        print(f"{name} 스프링 없음: 중력 토크 {v.min():+.1f}~{v.max():+.1f} N·m(화면 위치 환산 최대 {np.abs(v).max() / LEVER[j]:.0f} N)")
    for kind, label in (("coil", "코일"), ("gas", "가스")):
        print(f"\n[{label} 스프링 등가]" + ("" if kind == "coil" else " " + " · ".join(f"J{j + 1} r {r:.2f}, q0 {q0:+.2f}" for j, (r, q0) in GAS.items())))
        cases = [("출고 가운데(4.5 kg 균형)", {j: setting_for(kind, j, 4.5, "mid") for j in (1, 2)}),
                 ("출고 최대(7 kg도 위로)", {j: setting_for(kind, j, 7.0, "up") for j in (1, 2)})]
        for title, s in cases:
            desk = rest_report(kind, s)
            need = " · ".join(f"J{j + 1} {s[j]:.0f} N·m" for j in (1, 2)) if kind == "gas" else " · ".join(f"J{j + 1} springref {s[j]:+.2f} rad" for j in (1, 2))
            print(f" {title} — 나사 {need} · 놓은 뒤 지나는 자세의 최소 간격: 책상·물건 {desk:.0f} mm(≥40)")
            for kg in LOADS:
                cells = []
                for j in (1, 2):
                    v = net(kind, j, s[j], kg)
                    cells.append(f"J{j + 1} {v.min():+6.1f}~{v.max():+6.1f} (받침 {max(0, -v.min()) / LEVER[j]:3.0f} N·누름 {max(0, v.max()) / LEVER[j]:3.0f} N)")
                drop = [unpowered_drop(kind, s, kg, p)[1] for p in ("stand", "sit")]
                print(f"  {kg:3.1f} kg  " + "  ".join(cells) + f"  놓았을 때 최저 stand {drop[0]:+5.0f} / sit {drop[1]:+5.0f} mm")
        for mode, title in (("mid", "무게에 맞게 균형"), ("up", "무게에 맞게 살짝 위로(처지지 않는 가장 약한 조임)")):
            desk = rest_report(kind, {j: setting_for(kind, j, ct.MAX_KG, mode) for j in (1, 2)})
            print(f" {title} — 7 kg 조임으로 놓은 뒤 최소 간격: 책상·물건 {desk:.0f} mm")
            for kg in LOADS[1:]:
                s = {j: setting_for(kind, j, kg, mode) for j in (1, 2)}
                cells = []
                for j in (1, 2):
                    v = net(kind, j, s[j], kg)
                    md = motor_design(kind, j, s[j], kg, stop)
                    lim = ct.RULE * ct.available(ct.NEMA23_EG23)
                    cells.append(f"J{j + 1} {v.min():+5.1f}~{v.max():+5.1f} 설계 {md:4.1f}({md / lim:.0%})")
                drop = [unpowered_drop(kind, s, kg, p)[1] for p in ("stand", "sit")]
                print(f"  {kg:3.1f} kg  " + "  ".join(cells) + f"  놓았을 때 최저 stand {drop[0]:+5.0f} / sit {drop[1]:+5.0f} mm")


if __name__ == "__main__":
    import sys

    if "--brake" in sys.argv:
        import check_brake

        check_brake.main()
    else:
        main()
