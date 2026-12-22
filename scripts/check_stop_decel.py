"""정지 감속 시간 비교(50·100·150·200 ms): J2~J4 토크, 걸쇠 하중, 화면 모서리 정지 거리, 기준 자세 J2 정적 토크.

독립 검수의 계산 방법(역동역학으로 감속 중 관절 토크와 받침 넘어짐 모멘트를 구함)을 그대로 따른다.
- 질량·관성: models/final/inertia_exterior.json (최종 외형, 실측 전)
- 관절 원점·축: models/final/monitor_arm_joints.txt
- 반사 관성: models/gh1/return_routes.json IREF_kgm2
- 명령 속도·가속: config/arm.toml [joint]

넘어짐 모멘트는 책상 뒤끝(Y 134.017 mm, 상판 Z 5.5 mm) 기준이고 패드 힘 = 모멘트 ÷ 22.5 mm,
조임 토크 = 0.2 × 힘 × 18 mm(K = 0.2)다. 판·볼트 안전율은 폭 80·두께 6 mm 판, M6 8.8 볼트 3개 가정이다.
"모든 도달 상태" 값은 검수 방식의 전역 탐색(차분 진화, 저장소 밖)에서 찾은 가장 나쁜 상태를 다시 계산한 것이다.
실행: uv run python scripts/check_stop_decel.py
"""
from __future__ import annotations

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eye_level_arm.config import load_config  # noqa: E402

CFG = load_config()
SPEED = np.radians(CFG["joint"]["cmd_speed_deg_s"])
ACC = np.radians(CFG["joint"]["cmd_accel_deg_s2"])
IREF = json.loads((ROOT / "models/gh1/return_routes.json").read_text())["IREF_kgm2"]
A = np.loadtxt(ROOT / "models/final/monitor_arm_joints.txt", skiprows=5, max_rows=6, usecols=range(1, 7))
BODIES = json.loads((ROOT / "models/final/inertia_exterior.json").read_text())["bodies"]

LIMIT = np.array([38.5, 38.5, 7.511])     # J2~J4 전류 한도(출력축, D06-4)
RATED_J2 = 24.0                           # CSF-17 정격 토크
FACTOR = 1.35
EDGE_Y, DESK_Z, PAD_LEVER = 0.13401728764, 0.0055, 0.0225
DURS = (0.05, 0.10, 0.15, 0.20)
DELAY_SENSOR, DELAY_NEAR = CFG["safety"]["detection_delay_max_s"], 0.027   # 감지 지연 상한, 전환 22 ms + 계측 5 ms
NEAR_SPEED, NEAR_BUDGET = 0.24, 0.06587 - CFG["safety"]["item_gap_m"]


def model():
    xml, prev = "<mujoco><worldbody><body><freejoint/>", np.zeros(3)
    for j, b in enumerate(BODIES):
        if j:
            v = A[j - 1, :3]
            xml += f'<body pos="{" ".join(map(str, (v - prev) / 1000))}"><joint axis="{b["joint"]}" armature="{IREF[j - 1]}"/>'
            prev = v
        xml += ET.tostring(ET.Element("inertial", b["inertia"]), encoding="unicode")
    xml += "</body>" * 7 + "</worldbody></mujoco>"
    m = mj.MjModel.from_xml_string(xml)
    return m, mj.MjData(m)


MD = model()


def rne(q_deg, w=np.zeros(6), a=np.zeros(6)):
    m, d = MD
    d.qpos[7:] = np.radians(q_deg); d.qvel[6:] = w; d.qacc[6:] = a
    mj.mj_kinematics(m, d); mj.mj_comPos(m, d); mj.mj_comVel(m, d)
    r = np.empty(12); mj.mj_rne(m, d, 1, r)
    r[6:] += a * np.array(IREF)
    return r


def tip_moment(r):
    return r[3] - EDGE_Y * r[2] + DESK_Z * r[1]


def clamp(M):
    F = M / PAD_LEVER
    sig = M * 1000 / (80 * 6 ** 2 / 6)
    bolt = F * (33.5 / 5.5) / 3
    return F, 0.2 * F * 0.018, 276 / sig, 640 * 20.1 / bolt


def braking(q, v, dur, n=101):
    """감속 구간 전체에서 모멘트와 J2~J4 토크 절댓값의 최댓값"""
    q, v = np.asarray(q, float), np.asarray(v, float)
    rows = []
    for t in np.linspace(0, dur, n):
        r = rne(q + v * t * (1 - .5 * t / dur), np.radians(v) * (1 - t / dur), -np.radians(v) / dur)
        rows.append([tip_moment(r), *np.abs(r[7:10])])
    return np.max(rows, axis=0)


def rotation(axis, deg):
    a = np.asarray(axis, float); t = np.radians(deg); c, s = np.cos(t), np.sin(t); x, y, z = a
    return np.array([[c + x*x*(1-c), x*y*(1-c) - z*s, x*z*(1-c) + y*s],
                     [y*x*(1-c) + z*s, c + y*y*(1-c), y*z*(1-c) - x*s],
                     [z*x*(1-c) - y*s, z*y*(1-c) + x*s, c + z*z*(1-c)]])


CORNERS = np.array([[sx * 306, -385.9, 618 + sz * 182] for sx in (-1, 1) for sz in (-1, 1)])


def corners(q):
    T = np.eye(4)
    for ang, row in zip(q, A):
        R = np.eye(4); R[:3, :3] = rotation(row[3:], ang); R[:3, 3] = row[:3] - R[:3, :3] @ row[:3]
        T = T @ R
    return CORNERS @ T[:3, :3].T + T[:3, 3]


def edge_speed(q, v, h=1e-4):
    q, v = np.asarray(q, float), np.asarray(v, float)
    return np.linalg.norm((corners(q + v * h) - corners(q - v * h)) / (2 * h), axis=1).max()


def edge_decel_travel(q, v, dur, n=200):
    q, v = np.asarray(q, float), np.asarray(v, float)
    P = np.array([corners(q + v * t * (1 - .5 * t / dur)) for t in np.linspace(0, dur, n + 1)])
    return np.linalg.norm(np.diff(P, axis=0), axis=2).sum(0).max()


# 검수 반례: 6축 (−45,20,−74,23,72,28) → (45,−35,−154,−17,−18,92) 5 s 삼각 속도의 가운데
COUNTER = ((0, -7.5, -114, 3, 27, 60), (36, -22, -32, -16, -36, 25.6))
# 전역 탐색에서 찾은 감속 시간별 가장 나쁜 상태(관절각 °, 속도 °/s). 키: 넘어짐 모멘트(M)와 J2·J3·J4 토크
WORST = {
    0.05: {"M": ((0, -10.0, -113.8, 2.6, 26.9, 62.6), (36, -21.0, -32, -16, -36, 29.1)),
           "J2": ((0, -23.4, -124.2, 1.5, -20.6, -60.6), (-36, -14.3, -32, -16, 36, -30.1)),
           "J3": ((0, -7.5, -10.7, 9.1, -14.6, 62.4), (36, 22, 32, 16, 36, 29.2)),
           "J4": ((0, -7.5, -6.0, 3.6, -15.8, 62.2), (36, 22, 32, 16, 36, 29.3))},
    0.10: {"M": ((0, -28.7, -124.2, 3.6, 22.0, 59.1), (36, -10.5, -32, -16, -36, 30.8)),
           "J2": ((0, -31.2, -124.2, -3.4, -14.8, -60.2), (-36, -8.2, -32, -16, 36, -30.2)),
           "J3": ((0, -7.5, -1.9, 8.0, -8.5, 64.4), (36, 22, 32, 16, 36, 28.2)),
           "J4": ((0, -7.5, 4.1, 0.9, -9.8, 64.2), (36, 22, 32, 16, 36, 28.3))},
    0.15: {"M": ((0, -32.2, -124.2, -0.4, -17.3, -59.7), (-36, -7.0, -32, -16, 36, -30.5)),
           "J2": ((0, -33.1, -124.4, -6.0, -10.9, -60.8), (-36, -5.8, -31.9, -16, 36, -30.0)),
           "J3": ((0, -6.2, -0.3, 7.6, -5.9, 65.2), (36, 21.5, 32, 16, 36, 27.8)),
           "J4": ((0, -7.5, 9.3, -1.6, 7.1, -65.1), (-36, 22, 32, 16, -36, -27.8))},
    0.20: {"M": ((0, -33.4, -124.2, -3.0, -13.7, -60.3), (-36, -5.3, -32, -16, 36, -30.2)),
           "J2": ((0, -33.8, -128.2, -4.4, 8.1, 60.8), (36, -4.5, -30.4, -16, -36, 30.0)),
           "J3": ((0, -5.1, 0.1, 7.4, 4.3, -65.8), (-36, 21, 32, 16, -36, -27.5)),
           "J4": ((0, -7.5, 13.3, -4.4, 5.7, -65.8), (-36, 22, 32, 16, -36, -27.5))},
}
# 명령 속도 한도 안에서 화면 모서리가 가장 빠른 상태(무작위 2만 점 탐색)
FASTEST_EDGE = ((0, -9.2, -90.5, -0.1, -47.1, 21.6), (-36, 21.3, 32, 16, 36, 36))


def instant(q, v, dur):
    r = rne(q, np.radians(v), -np.radians(v) / dur)
    return tip_moment(r), np.abs(r[7:10])


# J1 ±90°로 옆으로 뻗은 경우(전역 탐색에서 찾은 가장 나쁜 상태). 옆으로 넘어짐은 고무 바닥 옆 끝(X ±73.417 mm)이 받침점이고
# 패드(X = 0)까지 지레 73.417 mm다. 볼트군은 걸쇠 세로판 위 M6 3개(X 0·±26.67 mm, Y 약 139.5 mm)로 보고, 수평력과
# 수직축 비틀림을 모두 볼트가 받는다고 둔 상한이다(실제로는 고무 바닥 마찰이 먼저 받는다).
SIDE_LEVER, BOLT_Y, BOLT_X = 0.07341728764, 0.1395, 0.02667
SIDE = {0.05: ((90, -12.1, -116.3, 2.5, 25.9, 62.4), (36, -20.1, -32, -16, -36, 29.2)),
        0.15: ((90, -32.0, -124.2, -1.2, 16.5, 59.9), (36, -7.2, -32, -16, -36, 30.4))}
SIDE_STATIC = (90, -35, -145, 7, 0, 0)
BOLT_WORST = ((90, -34.9, -141.3, 12.2, -3.5, -11.6), (-36, -1.3, -24.2, -16, 36, 36))


def moment_at(r, point):
    return r[3:6] - np.cross(point, r[:3])


def side_tip(r):
    """+90°로 돌린 팔이 −X 쪽 고무 끝을 축으로 넘어지려는 모멘트"""
    return moment_at(r, np.array([-SIDE_LEVER, 0, DESK_Z])) @ np.array([0, 1.0, 0])


def bolt_shear(r):
    Mz = moment_at(r, np.array([0, BOLT_Y, DESK_Z]))[2]
    return max(np.hypot(r[0] / 3, r[1] / 3 + Mz * x / (2 * BOLT_X ** 2)) for x in (-BOLT_X, 0, BOLT_X)), Mz


def main():
    print("[1] 검수 반례, 감속 구간 전체 최댓값")
    print("  감속   모멘트  패드 힘  조임   판 SF  볼트 SF | J2~J4 ×1.35 (N·m)       한도 대비")
    for dur in DURS:
        mx = braking(*COUNTER, dur)
        F, T, sp, sb = clamp(mx[0])
        need = FACTOR * mx[1:]
        print(f"  {dur*1000:3.0f} ms {mx[0]:6.2f} {F:7.0f} N {T:5.2f} {sp:6.2f} {sb:7.2f} | "
              f"{need[0]:6.2f} {need[1]:6.2f} {need[2]:5.2f}  {np.round(need / LIMIT * 100, 1)} %")
    print("[2] 모든 도달 상태에서 가장 나쁜 감속 시작 순간")
    for dur in DURS:
        M, _ = instant(*WORST[dur]["M"], dur)
        F, T, sp, sb = clamp(M)
        need = np.array([FACTOR * instant(*WORST[dur][f"J{k}"], dur)[1][k - 2] for k in (2, 3, 4)])
        print(f"  {dur*1000:3.0f} ms 모멘트 {M:6.2f} 패드 {F:5.0f} N 조임 {T:4.2f} 판 {sp:5.2f} 볼트 {sb:5.2f} | "
              f"J2~J4 ×1.35 {np.round(need, 2)} 한도 대비 {np.round(need / LIMIT * 100, 1)} % (계수 없이 {np.round(need / FACTOR / LIMIT * 100, 1)} %)")
    print("[3] 화면 모서리 정지 거리 (mm)")
    for name, (q, v) in (("반례", COUNTER), ("가장 빠른 모서리", FASTEST_EDGE)):
        ve = edge_speed(q, v)
        print(f"  {name}: 모서리 속도 {ve:.0f} mm/s")
        for dur in DURS:
            dd = edge_decel_travel(q, v, dur)
            print(f"    {dur*1000:3.0f} ms 감속만 {dd:5.1f} | +전환·계측 27 ms {dd + ve*DELAY_NEAR:5.1f} | +감지 지연 0.1 s {dd + ve*DELAY_SENSOR:5.1f}")
    print(f"  근접 구역 {NEAR_SPEED} m/s: 여유 {NEAR_BUDGET*1000:.2f} mm (65.87 − 40)")
    for dur in DURS:
        near = NEAR_SPEED * (DELAY_NEAR + dur / 2) * 1000
        look = DELAY_SENSOR + dur / 2
        print(f"    {dur*1000:3.0f} ms 정지 거리 {near:4.1f} mm {'들어감' if near <= NEAR_BUDGET*1000 else '넘음'} | "
              f"간격 예측: 감지 지연 + 감속 절반 {look:.3f} s ≤ {CFG['safety']['early_detect_s']} s")
    print("[4] 기준 자세 J2 정적 토크 (N·m, 정격 24)")
    rest = [CFG["rest"][f"j{k}_deg"] for k in range(1, 7)]
    for name, q in [("rest", rest)] + [(k, CFG["pose_deg"][k]) for k in ("sit", "recline", "retreat", "stand")]:
        g = abs(rne(q)[7])
        print(f"  {name:8s} {g:6.2f}  ×1.35 {g*FACTOR:6.2f}  정격 대비 {g/RATED_J2*100:5.1f} %")


    print("[5] J1 ±90° 옆으로 뻗음 (지레 73.4 mm, 최소 축력 1,233 N과 비교)")
    print(f"  정적(J2 −35, J3 −145, J4 7) 모멘트 {side_tip(rne(SIDE_STATIC)):.2f} N·m")
    for dur, (q, v) in SIDE.items():
        r = rne(q, np.radians(v), -np.radians(v) / dur)
        M = side_tip(r); F = M / SIDE_LEVER
        print(f"  {dur*1000:3.0f} ms 모멘트 {M:6.2f} N·m 패드 {F:4.0f} N(1,233 N의 {F/1233*100:4.1f} %) 조임 상당 {0.2*F*0.018:4.2f} "
              f"볼트 축력 SF {640*20.1/(F*33.5/5.5/3):5.2f} | 이 상태 볼트 전단 {bolt_shear(r)[0]:4.0f} N")
    q, v = BOLT_WORST
    sh, Mz = bolt_shear(rne(q, np.radians(v), -np.radians(v) / 0.15))
    print(f"  150 ms 볼트군 비틀림 최대: 수직축 모멘트 {Mz:.2f} N·m, 볼트 하나 전단 {sh:.0f} N(전단 항복 {0.577*640*20.1:.0f} N, 여유 {0.577*640*20.1/sh:.1f}배)")


if __name__ == "__main__":
    main()
