"""구동 토크 확인(D06-4 PR-A): 외형 4차(v4) 모델의 축별 필요 토크를 구하고 후보 구동 부품과 비교한다.

사용: uv run python scripts/check_torque.py [모델 파일, 기본 models/monitor_arm_v4.xml] [--strict] [--fit]

- 자세: models/exterior_v4/overrides.json의 pose_q_rad 다섯 개(sit·lean·recline·stand·head_forward, 외형 4차 확정 자세). 외형 4차는 head_forward도 다른 자세와
  같은 쪽 해라(v3는 J1이 반대쪽으로 도는 거울 해여서 뺐다) 균형 스프링 계산·정적·정지 토크에 모두 넣는다(외형 4차 원본 `docs/reference/exterior_v4/torque.md`와 같은 구성).
  이 파일은 자세 사이를 목표 간 최대 이동량으로 본다. 전환 경로(경유 포함)·기대기 후퇴 순서까지 훑는 계산은 check_torque_paths.py.
- 정적 토크: 모니터 질량 2·5·7 kg마다 중력 토크(MuJoCo qfrc_bias)에서 수동 힘(균형 스프링 qfrc_passive)을 뺀 값 = 구동기가 내야 할 토크.
- 동적 토크(R-11): 목표 5곳 사이 최대 이동량을 4.0 s 삼각 속도로 가다 0.6 s에 멈출 때 `최대 관성 × 최대 각속도 / 0.6 s`. 요구는 버튼 1 s 안(R-11)·USB 판정 0.4 + 정지 0.6 s(R-18)라 둘 다 지키는 0.6 s 하나를 쓴다(버튼을 1 s에 세우면 토크는 더 작다).
- 설계 토크 = (7 kg 정적 최댓값 + 정지 동적) × MARGIN(1.35, 허용). J2·J3는 **조절형 스프링**: 질량마다 springref만 다시 맞춘 상태(사용자가 나사로 균형을 맞춘 상태)의 정적 토크를 쓴다. 무게는 입력받지 않는다. 출고 때 조임은 2~7 kg의 가운데(4.5 kg)이고, 맞추기 전의 토크는 따로 출력한다. --fixed이면 XML에 적힌 고정 springref.
- 후보 비교: DRIVES 표의 사용 가능 토크 = min(모터 토크 × 감속비 × 효율, 감속기 최대 허용 토크). 판정은 정한 규칙대로 `설계 토크 ≤ 0.7 × 사용 가능 토크`(RULE)다. 값이 확인되지 않은 칸은 None(확인 필요)이라 판정하지 않는다.
- 백래시: 후보의 백래시(arcmin) × 관절축에서 화면 가운데까지 수직 거리(목표 5곳 최댓값)를 팔끝 위치 오차(mm)로 환산해 R-02 15 mm 몫과 비교한다(출력축 엔코더 폐루프로 줄어들 수 있으나 여기서는 최악으로 더한다).
- --fit: 4 kg 기준(부품 강성, 7 kg 확장 뒤에도 그대로)으로 J2·J3 균형 스프링 stiffness·springref를 맞춰 출력하고, 스프링을 달았을 때 잔여·설계 토크를 (고정 스프링 / 나사로 springref만 조절)로 비교한다.
- --strict: 판정이 FAIL인 후보가 있으면 종료 코드 1.
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as cr   # noqa: E402  (load_scene 재사용)

ROOT = Path(__file__).resolve().parent.parent
OVERRIDES = ROOT / "models/exterior_v4/overrides.json"
TARGETS = ["sit", "lean", "recline", "stand", "head_forward"]
MAX_KG = 7.0                    # kg. D03 R-15: 27인치 모니터 2~7 kg
PAYLOADS = (2.0, 5.0, MAX_KG)   # 장면 기본 5 kg
FACTORY_KG = 4.5                # 2~7 kg 가운데 조임(앞 출고안; 지금 제안은 최대 조임, check_hold.py)
T_MOVE, T_STOP = 4.0, 0.6       # s. R-03 이동 4.0 s, 정지 0.6 s(R-18 배분. R-11 버튼 1 s 안도 지킨다)
MARGIN = 1.35                   # 설계 여유(가정). 결정: 1.5 → 1.4 → 1.35(J3 3% 초과 해소)
RULE = 0.7                      # 정한 규칙: 설계 토크가 부품 사용 가능 토크의 70% 이하
R02_MM = 15.0                   # D03 R-02 중 모니터암이 화면을 놓는 오차 몫
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]

# 후보 구동. (이름, 모터 토크 N·m, 감속비, 효율, 감속기 최대 허용 N·m, 확인 상태/비고, 백래시 arcmin). 숫자는 모두 웹 검색 결과(2026-12-04~07), None은 확인 필요.
# 출처: StepperOnline EG23-G20(20:1, ≤20 arcmin, 최대 허용 30 N·m, 효율 94%) · EG17-G20(20:1, ≤20 arcmin, 최대 허용 12 N·m, 효율 94%) ·
#       MG23-G10(10:1, ≤30 arcmin, 최대 허용 15 N·m는 재판매처 표기, 효율은 확인 필요) · NEMA23 23HS30-2694S 1.85 N·m · NEMA17 17HS19-1684S 0.45 N·m ·
#       NEMA17 + 13.73:1 소형 유성(OZRobotics 17HS19-1684S-PG14: 최대 허용 3 N·m, 효율 80%, 백래시 최대 3° 표기 / StepperOnline 17HS19-0406S-PG14 백래시 약 1° 표기 → 상충).
NEMA23_EG23 = ("NEMA23+EG23-G20", 1.85, 20, 0.94, 30.0, "", 20)
NEMA17_EG17 = ("NEMA17+EG17-G20", 0.45, 20, 0.94, 12.0, "", 20)
NEMA17_PG14 = ("NEMA17+14:1 소형 유성(PG14)", 0.45, 13.73, 0.80, 3.0, "최대 허용 3 N·m라 70% 한도가 2.1 N·m. 백래시는 판매처마다 1°~3°로 상충", 60)
DRIVES = {
    "J1": [NEMA23_EG23,
           ("NEMA23+MG23-G10", 1.85, 10, None, None, "효율·최대 허용 토크 확인 필요(재판매처 15 N·m)", 30)],
    "J2": [NEMA23_EG23],
    "J3": [NEMA23_EG23,
           ("NEMA34+EG34-G20", None, 20, None, None, "EG34-G20 허용 토크·가격 확인 필요(EG34-G50은 100 N·m, $114.93)", 20)],
    "J4": [NEMA23_EG23,
           ("NEMA23+MG23-G10", 1.85, 10, None, None, "효율·최대 허용 토크 확인 필요(재판매처 15 N·m)", 30)],
    "J5": [NEMA23_EG23,
           ("NEMA23+MG23-G10", 1.85, 10, None, None, "효율·최대 허용 토크 확인 필요(재판매처 15 N·m)", 30)],
    "J6": [NEMA17_EG17, NEMA17_PG14],
}

# 전원 용량 추정용 코일 값(판매처 표기). 구동기 평균 전류·정지 전류 감소 기능은 확인 필요라 최악(모든 축이 정격 전류로 동시 유지)으로 본다.
COIL = {"NEMA23": (2.8, 1.1), "NEMA17": (1.68, 1.8)}     # (A/상, Ω/상). NEMA17 저항은 1.65~1.8 표기 상충 → 큰 값
PSU_W = 221.0                                              # Mean Well GST220A24-R7B 24 V 9.2 A 외장 어댑터(2026-12-15 결정, 221 W 표기, 24×9.2=220.8 W). 앞 판: 받침 안 LRS-150-24 154.8 W(삭제)
BRAKE_W = 11.5                                             # 브레이크 1개 전력(StepperOnline 제조사 사양, 2026-12-15, 확인 전). 앞 가정 4.5 W


def load(model_path):
    m = cr.load_scene(model_path)
    return m, mujoco.MjData(m)


def poses():
    return {k: np.array(v, dtype=float) for k, v in json.loads(OVERRIDES.read_text(encoding="utf8"))["pose_q_rad"].items()}


_BASE = {}


def set_payload(m, kg):
    """모니터 몸체 질량과 관성을 같은 비율로 바꾼다(기준 5.0 kg)."""
    b = m.body("monitor").id
    if id(m) not in _BASE:
        _BASE[id(m)] = (m.body_mass[b], m.body_inertia[b].copy())
    base_mass = _BASE[id(m)]
    r = kg / base_mass[0]
    m.body_mass[b] = kg
    m.body_inertia[b] = base_mass[1] * r


def needed_torque(m, d, q):
    """구동기가 내야 할 정적 토크(부호 있음): 중력·바이어스 − 수동 힘(스프링)."""
    d.qpos[:6] = q
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    return (d.qfrc_bias[:6] - d.qfrc_passive[:6]).copy()


def analyze(model_path, adjustable=True):
    """adjustable=True: J2·J3 스프링의 springref를 질량마다 다시 맞춘(나사로 균형을 맞춘) 상태로 정적 토크를 구한다."""
    m, d = load(model_path)
    P = poses()
    refs = {}
    if adjustable:
        for j in (1, 2):
            refs[j] = spring_study(model_path, j)["matched_ref"]
    out = {"static": {}, "spring_residual": {}, "adjustable": adjustable}
    for kg in PAYLOADS:
        set_payload(m, kg)
        for j, rr in refs.items():
            m.qpos_spring[m.jnt_qposadr[j]] = rr[kg]
        out["static"][kg] = {k: needed_torque(m, d, P[k]) for k in TARGETS}
    set_payload(m, MAX_KG)
    # 최대 관성(대각, 목표 5곳)
    inertia = np.zeros(6)
    for k in TARGETS:
        d.qpos[:6] = P[k]
        mujoco.mj_forward(m, d)
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, M)
        inertia = np.maximum(inertia, np.diag(M)[:6])
    travel = np.ptp(np.array([P[k] for k in TARGETS]), axis=0)
    omega = 2 * travel / T_MOVE
    stop = inertia * omega / T_STOP
    static_top = np.max([np.abs(out["static"][MAX_KG][k]) for k in TARGETS], axis=0)
    out.update(inertia=inertia, travel=travel, omega=omega, stop=stop, static_top=static_top,
               design=(static_top + stop) * MARGIN)
    out["static_max"] = {kg: np.max([np.abs(out["static"][kg][k]) for k in TARGETS], axis=0) for kg in PAYLOADS}
    out["arm_mass"] = float(sum(m.body_mass[m.body(n).id] for n in
                                ("arm_base", "j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist", "monitor_mount", "top_camera")))
    out["gravcomp"] = float(np.abs(m.body_gravcomp).sum())
    out["forcerange"] = m.actuator_forcerange[:6, 1].copy()
    out["model"] = m
    return out


def power_estimate(r):
    """전원 용량 하한 추정(W): 모든 축이 정격 전류로 동시에 유지할 때 코일 손실 + 이동 중 기계 출력(정적+정지 토크 × 최대 각속도 / 감속기 효율 0.94).
    구동기 효율·정지 전류 감소는 확인 필요라 반영하지 않았다."""
    copper = 0.0
    for name in ("NEMA23",) * 5 + ("NEMA17",):
        i, rr = COIL[name]
        copper += 2 * i * i * rr
    mech = float(np.sum((r["static_top"] + r["stop"]) * r["omega"]) / 0.94)
    return copper, mech


def available(c):
    """사용 가능 토크 상한. 모터·효율을 모르면 감속기 허용치만으로 상한을 둔다(상한이 필요 토크에 못 미치면 FAIL로 충분). 둘 다 없으면 None(확인 필요)."""
    _, motor, ratio, eff, gear_max = c[:5]
    if motor is not None and eff is not None:
        v = motor * ratio * eff
        return min(v, gear_max) if gear_max is not None else v
    return gear_max


def lever_mm(model_path):
    """관절축에서 화면 가운데까지 수직 거리(mm), 목표 5곳 최댓값. 백래시 → 팔끝 오차 환산용."""
    m, d = load(model_path)
    P = poses()
    sid = m.site("monitor_screen_center").id
    lev = np.zeros(6)
    for k in TARGETS:
        d.qpos[:6] = P[k]
        mujoco.mj_forward(m, d)
        for j in range(6):
            ax = d.xaxis[j]
            lev[j] = max(lev[j], np.linalg.norm(np.cross(ax, d.site_xpos[sid] - d.xanchor[j])))
    return lev * 1000


def spring_study(model_path, joint, kg_fit=4.0):
    """관절 하나(1=J2, 2=J3)에 평형 스프링 등가(-k(q-qref))를 달았을 때 잔여 토크.
    스프링을 끈 중력 토크를 구해 4 kg·목표 5곳 직선 맞춤으로 k, qref를 정하고,
    (고정) 같은 k·qref로 2~7 kg, (조절) 질량마다 qref만 다시 맞춘 잔여 최댓값을 돌려준다."""
    m, d = load(model_path)
    P = poses()
    m.jnt_stiffness[:] = 0
    tau = {}
    for kg in PAYLOADS + (kg_fit,):
        set_payload(m, kg)
        tau[kg] = np.array([needed_torque(m, d, P[k])[joint] for k in TARGETS])
    q = np.array([P[k][joint] for k in TARGETS])
    b, a = np.polyfit(q, tau[kg_fit], 1)
    k = -b
    qref = a / k
    out = {"k": k, "qref": qref, "fixed": {}, "matched": {}, "matched_ref": {}, "nospring": {}}
    for kg in PAYLOADS:
        out["nospring"][kg] = float(np.max(np.abs(tau[kg])))
        out["fixed"][kg] = (float(np.min(tau[kg] + k * (q - qref))), float(np.max(tau[kg] + k * (q - qref))))
        c = q + tau[kg] / k
        ref = (c.max() + c.min()) / 2
        out["matched"][kg] = float(np.max(np.abs(k * (c - ref))))
        out["matched_ref"][kg] = float(ref)
    return out


def factory_study(model_path):
    """출고 조임(FACTORY_KG에 맞춘 springref) 그대로 2·7 kg를 달았을 때(사용자가 아직 안 맞춤) 목표 5곳의 J2·J3 토크 최대 크기,
    그리고 2~7 kg를 맞추는 데 필요한 springref 범위(rad)를 돌려준다."""
    out = {}
    P = poses()
    for j in (1, 2):
        k = spring_study(model_path, j)["k"]
        m, d = load(model_path)
        m.jnt_stiffness[:] = 0
        ref = {}
        for kg in (PAYLOADS[0], FACTORY_KG, MAX_KG):
            set_payload(m, kg)
            c = np.array([P[p][j] + needed_torque(m, d, P[p])[j] / k for p in TARGETS])
            ref[kg] = float((c.max() + c.min()) / 2)
        m, d = load(model_path)
        m.qpos_spring[m.jnt_qposadr[j]] = ref[FACTORY_KG]
        worst = {}
        for kg in (PAYLOADS[0], MAX_KG):
            set_payload(m, kg)
            worst[kg] = float(max(abs(needed_torque(m, d, P[p])[j]) for p in TARGETS))
        out[j] = {"ref": ref, "worst": worst}
    return out


def fit_spring(model_path, kg=4.0):
    """(호환) J2 균형 스프링 stiffness, springref."""
    s = spring_study(model_path, 1, kg)
    return s["k"], s["qref"]


def main(argv):
    args = [a for a in argv if not a.startswith("--")]
    model = args[0] if args else str(ROOT / "models/monitor_arm_v4.xml")
    if "--fit" in argv:
        for j, name in ((1, "J2"), (2, "J3")):
            s = spring_study(model, j)
            print(f"{name} 균형 스프링(4 kg 기준): stiffness {s['k']:.2f} N·m/rad, springref {s['qref']:.3f} rad")
            for kg in PAYLOADS:
                lo, hi = s["fixed"][kg]
                print(f"  {kg:.0f} kg  스프링 없음 최대 {s['nospring'][kg]:5.1f} · 고정 스프링 잔여 {lo:+6.1f}~{hi:+6.1f} · springref 조절 {s['matched_ref'][kg]:+.3f} rad 잔여 ±{s['matched'][kg]:.1f}")
            dyn = analyze(model)["stop"][j]
            fixed_all = max(max(abs(v) for v in s["fixed"][kg]) for kg in PAYLOADS)
            matched_all = max(s["matched"].values())
            print(f"  설계 토크((잔여 최대 + 정지 {dyn:.1f}) × {MARGIN}): 고정 스프링(2~7 kg 전체) {(fixed_all + dyn) * MARGIN:.1f}, springref 조절 {(matched_all + dyn) * MARGIN:.1f}")
        return 0
    adjustable = "--fixed" not in argv
    r = analyze(model, adjustable=adjustable)
    lev = lever_mm(model)
    mm = r["model"]
    # arm_mass는 받침·링크·손목·마운트·상단 카메라의 합이고 모니터 몸체(`monitor`)는 들어 있지 않다. 앞 판은 여기서 모니터 질량을 한 번 더 빼
    # "모니터 제외 6.85 kg"(7 kg 하중일 때)처럼 틀리게 적었다. 토크 계산은 모델을 그대로 써서 영향이 없다.
    print(f"팔·받침 질량(모니터 제외 {r['arm_mass']:.2f} kg = 받침 {mm.body_mass[mm.body('arm_base').id]:.2f} + 가동부 {r['arm_mass'] - mm.body_mass[mm.body('arm_base').id]:.2f}, `models/monitor_arm_v4.xml` 가정값) · gravcomp 합 {r['gravcomp']:.0f}")
    print("정적 필요 토크(N·m, 목표 5곳 최댓값, " + ("J2·J3 springref를 하중마다 조절" if adjustable else "XML에 적힌 고정 springref") + ")")
    for kg in PAYLOADS:
        print(f"  {kg:.0f} kg  " + "  ".join(f"{j} {v:6.1f}" for j, v in zip(JOINTS, r["static_max"][kg])))
    print("최대 관성 kg·m²   " + "  ".join(f"{j} {v:5.2f}" for j, v in zip(JOINTS, r["inertia"])))
    print(f"정지 {T_STOP} s 토크  " + "  ".join(f"{j} {v:5.1f}" for j, v in zip(JOINTS, r["stop"])))
    print(f"설계 토크(×{MARGIN})   " + "  ".join(f"{j} {v:5.1f}" for j, v in zip(JOINTS, r["design"])))
    print("모델 구동기 한도   " + "  ".join(f"{j} {v:5.1f}" for j, v in zip(JOINTS, r["forcerange"])))
    print("관절축→화면 거리 mm " + "  ".join(f"{j} {v:5.0f}" for j, v in zip(JOINTS, lev)))
    # 스프링 안전여유: 스프링이 지탱하는 비율(스프링 없을 때 대비 설계 토크 감소)과 MARGIN
    for j, name in ((1, "J2"), (2, "J3")):
        s = spring_study(model, j)
        print(f"{name} 스프링 k {s['k']:.2f} N·m/rad · 7 kg 스프링 없음 최대 {s['nospring'][MAX_KG]:.1f} → 조절 후 잔여 ±{s['matched'][MAX_KG]:.1f} N·m · 안전여유 {MARGIN} (허용, 1.5→1.35)")
    for j, f in factory_study(model).items():
        print(f"{JOINTS[j]} 가운데 조임({FACTORY_KG} kg) springref {f['ref'][FACTORY_KG]:+.3f} rad · 맞추기 전 최대 토크 2 kg {f['worst'][2.0]:.1f} / 7 kg {f['worst'][MAX_KG]:.1f} N·m"
              f"(모델 한도 {r['forcerange'][j]:.1f}, 부품 70% {RULE * available(NEMA23_EG23):.1f}) · 조절 범위 {f['ref'][2.0]:+.3f}~{f['ref'][MAX_KG]:+.3f} rad")
    fails = 0
    print(f"후보 판정(설계 토크 ≤ {RULE:.0%} × 사용 가능 토크) · 백래시는 팔끝 오차(mm)")
    chosen = {}
    for j, need, lv in zip(JOINTS, r["design"], lev):
        for n, c in enumerate(DRIVES[j]):
            av = available(c)
            bl = "" if c[6] is None else f" · 백래시 {c[6]}′ → 팔끝 {c[6] / 60 * np.pi / 180 * lv:.1f} mm"
            if av is None:
                verdict = "확인 필요"
            else:
                full = c[1] is not None and c[3] is not None
                ok = need <= RULE * av
                verdict = f"{'PASS' if ok else 'FAIL'} (필요 {need:.1f} / 가용{'' if full else ' 상한'} {av:.1f} × {RULE} = {RULE * av:.1f} · 한도 대비 {need / (RULE * av):.0%})"
                if ok and not full:
                    verdict = "확인 필요 (상한만 알아 판정 못 함)"
                if n == 0:
                    fails += (not ok)
            print(f"  {j} {c[0]}: {verdict}{bl}" + (f" — {c[5]}" if c[5] else ""))
    copper, mech = power_estimate(r)
    tot = copper + mech
    print(f"전원 추정(최악): 코일 손실 {copper:.0f} W + 이동 기계 출력 {mech:.0f} W = {tot:.0f} W / GST220A24-R7B {PSU_W:.0f} W = {tot / PSU_W:.0%} (구동기 효율·정지 전류 감소 확인 필요)")
    print(f"FAIL {fails}곳(각 축 1순위 후보 기준)")
    return 1 if ("--strict" in argv and fails) else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
