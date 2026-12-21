"""J2 중력 보상용 상용 가스 스프링 두 개 설계 계산(2026-12-14 가스 스프링 2개안). check_torque_paths.py의 Study를 그대로 쓴다.

주의: 결과(7 kg J2 67%)는 이상화 값이다. 실제 카탈로그 부품으로 다시 맞추면 J2 113%로 한도를 넘는다. 2026-12-16 결정으로 J2 보상 기구는
남은 과제다(docs/D06-3_mechanism.md "J2 중력 보상 검토"). 계산 모델 기준이고 실물 검증은 하지 않았다.

실행: uv run --frozen python scripts/check_gas_spring.py

구조(전환 경로 전체 샘플의 7 kg 중력 토크에서 확인):
- J3 토크 = f(u), u = q2 + q3(아래팔의 절대 각도). J2 토크 = g(q2) + f(u). 그래서 하나의 스프링(q2만 보는 것)으로는 f(u) 몫(30 N·m 안팎)을 못 맞춘다.
- 스프링 A: 아래팔의 절대 각도 u를 보는 스프링(평행사변형 링크로 받침대 쪽에 잡는다). 일반화 힘이 J2·J3에 똑같이 걸려 f(u)를 J2·J3 둘 다에서 뺀다.
- 스프링 B: 위팔(q2)만 보는 스프링. g(q2)를 뺀다.
- 스프링 모델: 압축형 가스 스프링. 두 고정점이 관절축에서 a, b 떨어지고 각도 γ = γ0 ± θ. 길이 L = sqrt(a²+b²-2ab cos γ), 토크 = F·a·b·sin γ / L,
  힘 F = F1·(1 + (p-1)·압축량/행정). p = 1.3은 가스 스프링의 힘 증가(진행률) 가정값(추정, 판매처 표기 미확인). 행정은 경로에서 길이가 변하는 만큼(+6 mm).
- 부품 규격(힘·행정·가격)은 이 저장소에서 확인하지 못했다. 아래 F1·행정은 "이 정도 크기의 상용품을 찾아야 한다"는 요구값이다(추정).
- 무게 조절: 가스 스프링 힘은 고정이라 2~7 kg 맞춤은 고정점 거리(a)를 나사로 옮겨 토크를 비례로 바꾸는 방식으로 가정한다(조절 비율 s, 추정). 조절 없이 7 kg 맞춤 그대로인 경우도 같이 낸다.
- MuJoCo 모델은 이 스프링을 넣지 않는다(이번 범위 밖). 보상은 계산에서 빼는 토크로만 쓴다(가정값 방식 유지).
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import check_torque_paths as ctp  # noqa: E402

ctp.KG = (2.0, 5.0, 6.0, 7.0)
P_RATE = 1.3          # 가스 스프링 힘 진행률 가정(추정)
PAD = 0.006           # m. 행정 여유
SEED = 7


def spring_torque(theta, par, sgn, S=None):
    """par = (a, b, γ0, F1). theta(rad)에서의 토크(N·m, 부호는 sgn), 길이 L, 압축량. 길이 범위에서 행정을 정한다."""
    a, b, g0, F1 = par
    gam = g0 + sgn * theta
    L = np.sqrt(a * a + b * b - 2 * a * b * np.cos(gam))
    L_ext = L.max() + PAD / 2
    S = (L.max() - L.min() + PAD) if S is None else S
    x = L_ext - L
    F = F1 * (1 + (P_RATE - 1) * x / S)
    return F * a * b * np.sin(gam) / L, L, x, S, F


def fit(theta, y, sgn, rng, iters=6000, a_max=0.30, S_max=0.25):
    """max|y - 토크|가 최소가 되게 (a, b, γ0, F1)을 찾는다. 1+1 진화 전략."""
    best, bv = None, 1e9

    def cost(p):
        a, b, g0, F1 = p
        if not (0.04 <= a <= a_max and 0.04 <= b <= a_max and F1 > 0):
            return 1e9
        gam = g0 + sgn * theta
        if gam.min() < np.radians(3) or gam.max() > np.radians(357):
            return 1e9
        tq, L, x, S, F = spring_torque(theta, p, sgn)
        if S > S_max or L.min() < 0.05:
            return 1e9
        return float(np.abs(y - tq).max())

    for _ in range(40):
        p = np.array([rng.uniform(.06, .25), rng.uniform(.06, .25), rng.uniform(.4, 5.8), rng.uniform(100, 2500)])
        v = cost(p)
        step = np.array([.02, .02, .25, 120.])
        for i in range(iters // 40):
            q = p + rng.normal(size=4) * step
            w = cost(q)
            if w < v:
                p, v = q, w
            if i % 25 == 24:
                step *= 0.8
        if v < bv:
            best, bv = p, v
    return best, bv


def main():
    s = ctp.Study()
    rng = np.random.default_rng(SEED)
    Q = s.q
    u, q2 = Q[:, 1] + Q[:, 2], Q[:, 1]
    G = s.grav                                     # {kg: [샘플, 6]} 구동기가 내야 할 정적 토크(보상 전)
    f7 = G[7.0][:, 2]                               # J3 = f(u)
    g7 = G[7.0][:, 1] - G[7.0][:, 2]                # J2 − J3 = g(q2)
    print(f"[구조] 7 kg 전환 경로 {len(Q)}점. J3 토크 f(u): {f7.min():.1f}~{f7.max():.1f} N·m (u {np.degrees(u.min()):.0f}~{np.degrees(u.max()):.0f}°), "
          f"J2−J3 g(q2): {g7.min():.1f}~{g7.max():.1f} N·m (q2 {np.degrees(q2.min()):.0f}~{np.degrees(q2.max()):.0f}°)")
    sel = np.linspace(0, len(Q) - 1, 700).astype(int)
    out = {}
    for name, th, y in (("A(아래팔 u)", u, f7), ("B(위팔 q2)", q2, g7)):
        sgn_best = None
        for sgn in (1, -1):
            for sy in (1, -1):
                par, v = fit(th[sel], sy * y[sel], sgn, rng)
                if par is not None and (sgn_best is None or v < sgn_best[0]):
                    sgn_best = (v, par, sgn, sy)
        v, par, sgn, sy = sgn_best
        tq, L, x, S, F = spring_torque(th, par, sgn)
        comp = sy * tq
        a, b, g0, F1 = par
        out[name] = (th, comp, par, sgn, sy)
        print(f"\n[스프링 {name}] 고정점 거리 a {a * 1000:.0f} mm · b {b * 1000:.0f} mm · 길이 {L.min() * 1000:.0f}~{L.max() * 1000:.0f} mm · "
              f"필요 행정 {S * 1000:.0f} mm · 펼친 길이 약 {(L.max() + PAD / 2) * 1000:.0f} mm · 펼쳤을 때 힘 F1 {F1:.0f} N → 눌렀을 때 {F.max():.0f} N · 맞춘 오차 최대 {v:.1f} N·m")
    cA, cB = out["A(아래팔 u)"][1], out["B(위팔 q2)"][1]
    peak7 = np.abs(G[7.0][:, 1:3]).max(0)
    J = ctp._ct.JOINTS
    print("\n[보상 후 정적 토크 · 7 kg 맞춤 스프링] (kg: 구동기가 내는 최대 N·m, 보상률 = 1 − 잔여/보상 전 최대)")
    res = {}
    for kg in (2.0, 5.0, 6.0, 7.0):
        t = G[kg]
        for adjust in (False, True):
            best = None
            for sc in (np.linspace(0.1, 1.2, 111) if adjust else (1.0,)):
                r2 = t[:, 1] - sc * (cA + cB)
                r3 = t[:, 2] - sc * cA
                m = max(np.abs(r2).max() / s.limit[1], np.abs(r3).max() / s.limit[2])
                if best is None or m < best[0]:
                    best = (m, sc, np.abs(r2).max(), np.abs(r3).max())
            res[kg, adjust] = best
            pk = np.abs(t[:, 1:3]).max(0)
            print(f"  {kg:.0f} kg {'나사로 조절 s=%.2f' % best[1] if adjust else '조절 없음      '}: J2 {best[2]:5.1f} (보상률 {100 * (1 - best[2] / pk[0]):4.0f}%) · J3 {best[3]:5.1f} (보상률 {100 * (1 - best[3] / pk[1]):4.0f}%)")
    print("\n[설계 토크 = (잔여 정적 + 정지 동적) × 1.35, 70% 한도 21.0 N·m] J2% / J3% (한도 대비)")
    for t_stop in (0.6, 1.0):
        dyn = s.dynamic(t_stop)
        print(f"  정지 {t_stop} s: 동적 J2 {dyn[1]:.1f} J3 {dyn[2]:.1f} N·m")
        for kg in (2.0, 5.0, 6.0, 7.0):
            row = []
            for adjust in (False, True):
                _, sc, r2, r3 = res[kg, adjust]
                d2, d3 = (r2 + dyn[1]) * ctp._ct.MARGIN, (r3 + dyn[2]) * ctp._ct.MARGIN
                row.append(f"{'조절' if adjust else '고정'} J2 {d2:5.1f}({100 * d2 / s.limit[1]:3.0f}%) J3 {d3:5.1f}({100 * d3 / s.limit[2]:3.0f}%)")
            print(f"    {kg:.0f} kg  " + " | ".join(row))
    print("\n[참고] 이상적 보상(check_torque_paths ideal90/ideal80, 7 kg): 정지 1.0 s J2 70%·J3 72%, 정지 0.6 s J2 93%·J3 81%")


if __name__ == "__main__":
    main()
