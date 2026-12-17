"""외형 4차 토크 재확인(전환 경로 전체): J2·J3 중력 보상 방식 × 정지 시간. 외형 4차 원본 `scripts/check_torque_options.py`(docs/reference/exterior_v4/torque2·3.md)를 이 저장소 모델로 옮긴 것.

실행: uv run --frozen python scripts/check_torque_paths.py
- 자세: 전환 11개 + 기대기에서 떠나는 승인 순서 5개(recline_leave.py)의 실제 경로(출발·경유·도착을 선형 보간, 0.5° 간격). 경유·후퇴 자세는 models/exterior_v4/overrides.json.
- 하중: 모니터 2·5·7 kg(D03 R-15) + 상단 카메라 0.060 kg, ×1.35, 70% 규칙은 check_torque 그대로. 모델은 models/monitor_arm_v4.xml(질량은 D06-4 가정).
- 정적: ideal90/ideal80 = 중력 토크의 10%/20%가 남는 이상적 무게 보상(기구는 설계하지 않은 가정). spring = 조절형 선형 스프링(k는 모델 XML, check_torque --fit),
  springref는 질량마다 "각도 범위 가운데를 지나는 실제 전환 자세"에서 잔여 0이 되게 맞춘다. best = 같은 k로 다섯 자세 잔여 최대를 최소화. none = 보상 없음.
- 동적: 최대 대각 관성 × 전환 최고 각속도 / 정지 시간. 이동은 4.0 s 삼각 속도(후퇴만 2.0 s), 최고 속도 = 2/T × (구간 이동량 / 구간의 경로 비율).
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import check_torque as _ct  # noqa: E402
import recline_leave as leave  # noqa: E402

ROOT = _ct.ROOT
MODEL = str(ROOT / "models/monitor_arm_v4.xml")
OVERRIDES = ROOT / "models/exterior_v4/overrides.json"
POSES_ALL = ROOT / "models/exterior_v4/json/poses.json"
FIVE = ["sit", "lean", "recline", "stand", "head_forward"]
KG = (2.0, 5.0, 7.0)
STOPS = (0.1, 0.3, 0.5, 0.6, 1.0)
METHODS = ("ideal90", "ideal80", "spring", "best", "none")
STEP_DEG = 0.5
BRAKE_KG = {"j1_link": 0.35, "j2_link": 0.35}                       # R-19 브레이크 모터(+0.35 kg씩, 팔꿈치 몫은 위팔 질량에 더한 근사)
KR = {"zero": "0자세", "sit": "앉기", "lean": "숙이기", "recline": "기대기", "stand": "서기", "head_forward": "거북목", "retreat": "후퇴"}
_ct.PAYLOADS = KG


class Study:
    def __init__(self, extra_mass=None, design_kg=7.0):
        """extra_mass={몸체: kg}는 최신 결정 대조용(브레이크 모터 질량)."""
        self.ct = ct = _ct
        o = json.loads(OVERRIDES.read_text(encoding="utf8"))
        zero = json.loads(POSES_ALL.read_text(encoding="utf8"))["poses"]["zero"]["q_rad"]
        ct.TARGETS = list(FIVE)
        self.pose = {"zero": np.array(zero, float), **{k: v for k, v in ct.poses().items() if k in FIVE}}
        self.five = np.array([self.pose[n] for n in FIVE])
        self.paths = {k: [self.pose[k.split(">")[0]], *map(np.array, via), self.pose[k.split(">")[1]]]
                      for k, via in o["transition_via_rad"].items()}
        self.paths.update(leave.legs(self.pose))              # 기대기에서 떠나는 승인 순서(들어오는 길은 위 11개 그대로)
        self.pose["retreat"] = leave.Q
        self.m, self.d = ct.load(MODEL)
        self.k = self.m.jnt_stiffness[1:3].copy()
        self.m.jnt_stiffness[:] = 0
        for body, kg in (extra_mass or {}).items():
            self.m.body_mass[self.m.body(body).id] += kg
        self.design_kg = design_kg
        self.samples = {k: self.interp(p) for k, p in self.paths.items()}
        self.q = np.concatenate(list(self.samples.values()))
        self.grav = {kg: self.gravity(self.q, kg) for kg in sorted(set(KG) | {design_kg})}
        self.grav5 = {kg: self.gravity(self.five, kg) for kg in self.grav}
        self.mid = {j: self.mid_posture(j) for j in (1, 2)}
        self.inertia = self.max_inertia(self.q)

    @staticmethod
    def interp(pts):
        out = [pts[0][None]]
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(np.ceil(np.degrees(np.abs(b - a).max()) / STEP_DEG)))
            out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
        return np.concatenate(out)

    def gravity(self, qs, kg):
        self.ct.set_payload(self.m, kg)
        return np.array([self.ct.needed_torque(self.m, self.d, q) for q in qs])

    def max_inertia(self, qs):
        self.ct.set_payload(self.m, self.design_kg)
        out = np.zeros(6)
        M = np.zeros((self.m.nv, self.m.nv))
        for q in qs:
            self.d.qpos[:6] = q
            mujoco.mj_forward(self.m, self.d)
            mujoco.mj_fullM(self.m, self.d, M)
            out = np.maximum(out, np.diag(M)[:6])
        return out

    def mid_posture(self, j):
        """다섯 자세의 j 각도 범위 가운데. 범위 양 끝 자세 사이의 실제 전환에서 그 각도를 지나는 자세."""
        col = self.five[:, j]
        mid = (col.min() + col.max()) / 2
        ends = {FIVE[int(col.argmin())], FIVE[int(col.argmax())]}
        key = next(k for k in self.paths if set(k.split(">")) == ends)
        qs = self.interp(self.paths[key])
        return qs[int(np.abs(qs[:, j] - mid).argmin())]

    def springref(self, j, method, kg):
        k = self.k[j - 1]
        if method == "spring":
            return self.mid[j][j] + self.gravity(self.mid[j][None], kg)[0, j] / k
        c = self.five[:, j] + self.grav5[kg][:, j] / k
        return (c.max() + c.min()) / 2

    def residual(self, j, method, kg, qs=None, grav=None):
        """J(j+1) 구동기가 내는 정적 토크(부호 있음)."""
        qs = self.q if qs is None else qs
        grav = self.grav[kg] if grav is None else grav
        tau = grav[:, j]
        if method == "none":
            return tau
        if method.startswith("ideal"):
            return tau * (1 - int(method[5:]) / 100)
        return tau + self.k[j - 1] * (qs[:, j] - self.springref(j, method, kg))

    def static(self, method, kg=None, qs=None, grav=None):
        """축별 |정적 토크| 최댓값. J1·J4~J6은 방식과 무관(보상 없음)."""
        kg = self.design_kg if kg is None else kg
        qs = self.q if qs is None else qs
        grav = self.grav[kg] if grav is None else grav
        out = np.abs(grav).max(0)
        for j in (1, 2):
            out[j] = np.abs(self.residual(j, method, kg, qs, grav)).max()
        return out

    def t_move(self, key):
        """계획 이동 시간(s). 후퇴만 2.0 s, 나머지 4.0 s."""
        return leave.MOVE_S if key == "recline>retreat" else self.ct.T_MOVE

    def omega(self, key, t_move=None):
        """전환 하나의 축별 최고 각속도(rad/s)."""
        t_move = t_move or self.t_move(key)
        pts = self.paths[key]
        seg = np.array([b - a for a, b in zip(pts, pts[1:])])
        frac = np.abs(seg).max(1) / np.abs(seg).max(1).sum()
        return 2 / t_move * (np.abs(seg) / frac[:, None]).max(0)

    def travel(self, key):
        """축별 이동량(rad). 경유가 있으면 구간 이동량의 합."""
        pts = self.paths[key]
        return sum(np.abs(b - a) for a, b in zip(pts, pts[1:]))

    def dynamic(self, t_stop, key=None):
        omega = np.max([self.omega(k) for k in ([key] if key else self.paths)], axis=0)
        return self.inertia * omega / t_stop

    def design(self, method, t_stop):
        return (self.static(method) + self.dynamic(t_stop)) * self.ct.MARGIN

    @property
    def limit(self):
        return np.array([self.ct.RULE * self.ct.available(self.ct.DRIVES[j][0]) for j in self.ct.JOINTS])

    def percent(self, method, t_stop):
        return self.design(method, t_stop) / self.limit * 100

    def move_time(self, key, methods, t_stop):
        """J2·J3 방식=methods일 때 이 전환이 모든 축 70% 안이 되는 가장 짧은 이동 시간(s). 정적만으로 넘으면 inf.
        정적은 그 전환 경로 위 값, 관성은 전체 최댓값."""
        qs = self.samples[key]
        grav = self.gravity(qs, self.design_kg)
        st = np.abs(grav).max(0)
        for j, method in zip((1, 2), methods):
            st[j] = np.abs(self.residual(j, method, self.design_kg, qs, grav)).max()
        room = self.limit / self.ct.MARGIN - st
        if (room <= 0).any():
            return np.inf
        need = self.inertia * self.omega(key, 1.0) / t_stop     # 이동 1 s일 때의 정지 토크
        return float((need / room).max())

    def screen_speed(self, key):
        """화면 가운데 최고 속도(m/s)."""
        qs = self.samples[key]
        sid = self.m.site("monitor_screen_center").id
        xyz = []
        for q in qs:
            self.d.qpos[:6] = q
            mujoco.mj_forward(self.m, self.d)
            xyz.append(self.d.site_xpos[sid].copy())
        step = np.abs(np.diff(qs, axis=0)).max(1)
        length = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
        total = sum(np.abs(b - a).max() for a, b in zip(self.paths[key], self.paths[key][1:]))
        ok = step > 1e-9
        return float((length[ok] / (step[ok] / total)).max() * 2 / self.t_move(key))

    def min_compensation(self, j, t_stop):
        """이상적 보상으로 J(j+1)이 70% 안이 되는 최소 보상률(%). 불가면 None."""
        room = self.limit[j] / self.ct.MARGIN - self.dynamic(t_stop)[j]
        if room < 0:
            return None
        return max(0.0, 1 - room / np.abs(self.grav[self.design_kg][:, j]).max()) * 100


def report(s):
    J = s.ct.JOINTS
    print("스프링 k", s.k.round(2), "· 최대 관성", s.inertia.round(2), "· 70% 한도", s.limit.round(1))
    for j in (1, 2):
        print(f"{J[j]} 각도 범위 가운데 {np.degrees(s.mid[j][j]):.1f}°")
    print("\n[정적 N·m] 전환 경로 최댓값(괄호: 다섯 자세만)")
    for method in METHODS:
        for kg in KG:
            a, b = s.static(method, kg), s.static(method, kg, s.five, s.grav5[kg])
            print(f"  {method:8s} {kg:.0f} kg  J2 {a[1]:5.1f} ({b[1]:5.1f})  J3 {a[2]:5.1f} ({b[2]:5.1f})")
    print("\n[J1·J4~J6 정적]", {J[i]: round(float(s.static("none")[i]), 1) for i in (0, 3, 4, 5)})
    for t in STOPS:
        print(f"\n[정지 {t} s] 동적 N·m " + "  ".join(f"{j} {v:.1f}" for j, v in zip(J, s.dynamic(t))))
        for method in METHODS:
            d, p = s.design(method, t), s.percent(method, t)
            print(f"  {method:8s} " + "  ".join(f"{j} {a:5.1f}({b:4.0f}%)" for j, a, b in zip(J, d, p)))
        print("  최소 이상 보상률 %", {J[j]: s.min_compensation(j, t) and round(s.min_compensation(j, t), 1) for j in (1, 2)})
    print("\n[전환 11개 + 기대기에서 떠나는 5개] 이동량 J1~J6(°) · 화면 최고 속도 · 정지 거리 mm(0.6/1.0 s) · J2 90%+J3 80%일 때 70% 안이 되는 최소 이동 시간 s(정지 0.6/1.0 s, 7 kg)")
    for key in s.paths:
        a, b = key.split(">")
        v = s.screen_speed(key)
        print(f"  {KR[a]}→{KR[b]}: " + " ".join(f"{x:.0f}" for x in np.degrees(s.travel(key)))
              + f" · {v:.3f} m/s · " + "/".join(f"{v * t / 2 * 1000:.0f}" for t in (0.6, 1.0)) + " mm · "
              + "/".join(f"{s.move_time(key, ('ideal90', 'ideal80'), t):.2f}" for t in (0.6, 1.0)))


def main(argv):
    s = Study()
    report(s)
    b = Study(BRAKE_KG)
    print("\n[J2·J3 브레이크 모터 질량 포함(+0.35 kg씩)] 7 kg, J2 90%·J3 80%")
    for t in (0.6, 1.0):
        d = b.design("ideal90", t)
        p = b.percent("ideal90", t)
        pj3 = b.percent("ideal80", t)
        print(f"  정지 {t} s: J2 {p[1]:.0f}% J3 {pj3[2]:.0f}% (브레이크 없을 때 J2 {s.percent('ideal90', t)[1]:.0f}% J3 {s.percent('ideal80', t)[2]:.0f}%)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
