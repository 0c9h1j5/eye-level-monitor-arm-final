"""클램프 당김력·넘어짐 여유(정적). 링크 질량은 `models/monitor_arm_v4.xml` 한 기준이다.

사용: uv run --frozen python scripts/check_clamp.py [--model 경로] [--kg 7] [--extra-mass] [--gas-kg 1.0 --gas-at j2|j3]
      uv run --frozen python scripts/check_clamp.py --verify   (원본 4차 보고의 60.1 N·-92.7 mm 재현 확인)

계산 방법(외형 4차 보고 `docs/reference/exterior_v4/report.md` "클램프 정적 힘"의 방법을 이 저장소 모델에 옮긴 것, 마찰 0, 정적):
- 받침이 책상 앞 끝(받침 앞 모서리 y = 81.5 mm)을 축으로 앞으로 넘어지려 한다. 전체 무게중심(MuJoCo subtree_com)이 그 모서리보다 사람 쪽(-y)에 있으면
  넘어짐 모멘트 M = 무게 × (81.5 mm - 무게중심 y)이고, 그 값이 곧 "넘어짐 여유"(무게중심 y - 81.5 mm, 음수면 클램프 없이는 넘어짐)다.
- 클램프 나사 둘(y 272·326 mm)은 받침이 앞 모서리를 축으로 돌 때 늘어나는 탄성체로 보고 인장력이 모서리로부터의 거리에 비례한다고 가정한다
  (원본 4차 보고의 나사 힘 33.8 / 26.3 N 비가 이 가정과 맞는다). 당김력 = 두 나사 인장력의 합. 한 나사만 일하면 M / (그 나사 거리).
- 나사·패드·책상 판의 강도, 조임력, 마찰, 동하중은 보지 않는다(원본과 같다). "눌림"(앞 모서리 반력)은 원본 값을 재현하지 못해 구하지 않는다.
- 자세·전환: 다섯 자세와 전환 11개 + 기대기 후퇴 5개의 실제 경로(check_torque_paths.Study, 0.5° 간격).
"""
import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import check_torque as ct  # noqa: E402
import check_torque_paths as ctp  # noqa: E402

G = 9.81
Y_FRONT = 0.0815           # m. 받침 앞 모서리(앞이 받친다는 가정, 원본 4차 보고)
Y_SCREWS = (0.272, 0.326)  # m. 클램프 나사 y(앞 나사, 뒤 나사)
MASS_POINT = {1: ('j1_link', (0, 0, 0.115)), 2: ('j2_link', (0, 0, 0.385))}
EXTRA_J2_J3 = {1: 0.35, 2: 0.35}   # kg. 회귀용 모터 23HS30-2804D-B200 1.55 kg - 일반 모터 1.20 kg(D06-4)
ORIGINAL = {"pull_n": 60.1, "margin_mm": -92.7}   # 원본 4차 보고(기대기 580, 모니터 5.22 kg 포함 14.59 kg)


def clamp_loads(total_kg, com_y):
    """총 질량(kg), 무게중심 y(m) → (넘어짐 여유 mm, 넘어짐 모멘트 N·m, 당김력 N, 한 나사만 일할 때 N)."""
    margin = com_y - Y_FRONT
    moment = max(0.0, -margin * total_kg * G)
    d = np.array(Y_SCREWS) - Y_FRONT
    pull = moment * d.sum() / (d @ d)
    return margin * 1000, moment, pull, moment / d.min()   # 한 나사만: 가까운(앞) 나사 하나가 전부 맡는 경우


def add_point_mass(m, body, pos, kg):
    """몸체에 점질량을 더한다."""
    b = m.body(body).id
    M, c = m.body_mass[b], m.body_ipos[b].copy()
    Mn = M + kg
    cn = (M * c + kg * np.array(pos)) / Mn
    shift = M * np.sum((c - cn) ** 2) + kg * np.sum((np.array(pos) - cn) ** 2)
    m.body_mass[b] = Mn
    m.body_ipos[b] = cn
    m.body_inertia[b] = m.body_inertia[b] + shift
    mujoco.mj_setConst(m, mujoco.MjData(m))


def sweep(model, kg=None, extra_mass=False, gas_kg=0.0, gas_at="j2"):
    """모든 자세·전환 표본의 최악 값과 다섯 자세별 값. kg=None이면 모델의 모니터 질량 그대로."""
    study = ctp.Study()
    if "exterior" in Path(model).name:   # 구동기 없는 원본 모델은 자체 장면 파일로 읽는다
        m = mujoco.MjModel.from_xml_path(str(ctp.ROOT / "scenes/desk_exterior_v4.xml"))
        d = mujoco.MjData(m)
    else:
        m, d = ct.load(model)
    if kg is not None and "monitor" in [m.body(i).name for i in range(m.nbody)]:
        ct.set_payload(m, kg)
    if extra_mass:
        for joint, kg_extra in EXTRA_J2_J3.items():
            add_point_mass(m, *MASS_POINT[joint], kg_extra)
    if gas_kg:
        # 가스 스프링 2개: 질량·위치 모두 가정. j2 = 어깨 축(받침 쪽, 넘어짐에 유리한 쪽), j3 = 팔꿈치 축(바깥쪽, 불리한 쪽)
        body, pos = MASS_POINT[1] if gas_at == "j2" else MASS_POINT[2]
        add_point_mass(m, body, pos, gas_kg)
    mujoco.mj_setConst(m, d)   # 질량을 바꾼 뒤 body_subtreemass를 다시 계산
    base = m.body("arm_base").id
    total = float(m.body_subtreemass[base])

    def at(q):
        d.qpos[:6] = q
        mujoco.mj_forward(m, d)
        return clamp_loads(total, float(d.subtree_com[base][1]))

    rows = np.array([at(q) for q in study.q])
    five = {n: at(study.pose[n]) for n in ctp.FIVE}
    worst = int(rows[:, 2].argmax())
    # 클램프 없이 올려만 둘 때 받침이 더 있어야 하는 질량(받침 무게중심이 앞 모서리에서 떨어진 만큼 비례): 가장 나쁜 표본 기준
    d.qpos[:6] = study.q[worst]
    mujoco.mj_forward(m, d)
    base_m = float(m.body_mass[base])
    base_y = float(d.xipos[base][1])
    others_moment = -(d.subtree_com[base][1] - Y_FRONT) * total + base_m * (base_y - Y_FRONT)
    need_base = others_moment / (base_y - Y_FRONT) if others_moment > 0 else 0.0
    return {"total_kg": total, "base_kg": base_m, "worst": rows[worst], "five": five,
            "min_margin_mm": rows[:, 0].min(), "need_base_kg": need_base}


def report(title, r):
    w = r["worst"]
    print(f"{title}: 총 {r['total_kg']:.2f} kg(받침 {r['base_kg']:.2f}) · 최악 당김 {w[2]:.1f} N(한 나사만 {w[3]:.1f} N) · 넘어짐 여유 최소 {r['min_margin_mm']:.1f} mm · "
          f"클램프 없이 올려만 두려면 받침 약 {r['need_base_kg']:.1f} kg")
    print("    다섯 자세(여유 mm / 당김 N): " + ", ".join(f"{n} {v[0]:.1f}/{v[2]:.1f}" for n, v in r["five"].items()))


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(ctp.MODEL))
    ap.add_argument("--kg", type=float, default=None)
    ap.add_argument("--extra-mass", action="store_true")
    ap.add_argument("--gas-kg", type=float, default=0.0)
    ap.add_argument("--gas-at", default="j2", choices=("j2", "j3"))
    ap.add_argument("--verify", action="store_true")
    a = ap.parse_args(argv)
    if a.verify:
        r = sweep(str(ctp.ROOT / "models/monitor_arm_exterior_v4.xml"))
        report("원본 4차 모델(받침 5.07·모니터 5.22 kg 포함 14.59 kg)", r)
        print(f"    원본 보고: 당김 {ORIGINAL['pull_n']} N, 넘어짐 여유 {ORIGINAL['margin_mm']} mm(기대기 580)")
        return 0
    base = sweep(a.model, kg=a.kg, extra_mass=a.extra_mass, gas_kg=a.gas_kg, gas_at=a.gas_at)
    report(f"{Path(a.model).name} 모니터 {a.kg if a.kg is not None else '모델 기본'} kg 추가 질량 {'포함' if a.extra_mass else '없음'}"
           + (f" 가스 스프링 {a.gas_kg:.1f} kg({a.gas_at})" if a.gas_kg else ""), base)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
