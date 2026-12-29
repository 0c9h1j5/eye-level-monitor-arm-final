"""최종 확인 장면(scenes/desk_final.xml)에서 세 자세의 R-01·R-02·R-14와 간격, 센서가 덮는 범위를 잰다.

위치와 각은 모두 MuJoCo 장면(mj_forward)에서 읽는다. 추정식·역기구학은 쓰지 않는다. 팔 간격은 장면에 불러온 메시 삼각형을
장면 좌표에 놓고 FCL로 잰다(MuJoCo 기본 접촉은 메시를 볼록 껍질로 바꾸므로 쓰지 않는다).
trimesh·python-fcl이 필요해 저장소 밖 환경에서 돌린다(scripts/README.md).

실행: python scripts/final/measure_scene.py <결과.json> <결과.csv>
"""
import csv
import itertools
import json
import sys
import tomllib
from pathlib import Path

import fcl
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CFG = tomllib.loads((ROOT / "config/arm.toml").read_text(encoding="utf-8"))
AL, SAFE, POSE = CFG["alignment"], CFG["safety"], CFG["pose_deg"]
TILT_TOL_DEG = AL["tilt_deg"]                                # D03 R-14
RECLINE_GAZE_DEG = 32.0                            # scripts/check_reach_final.py RECLINE_GAZE_DEG, tests/unit/test_pose_routes.py GAZE_DEG
GAZE_SOURCE = "scripts/check_reach_final.py RECLINE_GAZE_DEG = 32, tests/unit/test_pose_routes.py GAZE_DEG, docs/D06-3_mechanism.md 세 자세 도달 추정"
ARM = ["arm_base", "column", "link1", "link2", "wrist", "gimbal", "monitor"]
GROUPS = {
    "책상": ["desk"], "의자": ["chair", "chair_back"],
    "머그컵": ["item_mug"], "노트북": ["item_laptop"], "스피커": ["item_speaker"], "키보드": ["item_keyboard"],
    "사람": ["person_user", "person_user_head", "person_user_thigh", "person_user_shin"]}
ITEMS = ["머그컵", "노트북", "스피커", "키보드"]
CASES = [  # 이름, 키프레임(사람), 관절각, 시선 각, 구실
    ("앉기", "sit", POSE["sit"], 0.0, "판정"), ("기대기", "recline", POSE["recline"], RECLINE_GAZE_DEG, "판정"),
    ("서기", "stand", POSE["scene_stand"], 0.0, "판정"), ("서기(영상 각)", "stand", POSE["stand"], 0.0, "참고"),
    ("숙이기", "lean", POSE["sit"], 0.0, "참고(경고 자세, 화면은 앉기 유지)"), ("고개 내밂", "head_forward", POSE["sit"], 0.0, "참고(경고 자세, 화면은 앉기 유지)"),
    ("쉬는 자세", "rest", [CFG["rest"][f"j{k}_deg"] for k in range(1, 7)], None, "간격만")]


class Scene:
    def __init__(self):
        self.m = m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk_final.xml"))
        self.d = mujoco.MjData(m)
        self.geoms = {m.body(b).name: [g for g in range(m.ngeom) if m.geom_bodyid[g] == b] for b in range(m.nbody)}
        self.bvh = {}
        for b in ARM:
            for g in self.geoms[b]:
                k = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[k]:][:m.mesh_vertnum[k]].astype(float) * 1000
                f = m.mesh_face[m.mesh_faceadr[k]:][:m.mesh_facenum[k]]
                o = fcl.BVHModel()
                o.beginModel(len(v), len(f))
                o.addSubModel(v, f.astype(np.int32))
                o.endModel()
                self.bvh[g] = o

    def set(self, key, q_deg):
        self.set_rad(key, np.radians(q_deg))

    def set_rad(self, key, q_rad):
        m, d = self.m, self.d
        mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
        d.qpos[[m.joint(f"J{i}").qposadr[0] for i in range(1, 7)]] = q_rad
        mujoco.mj_forward(m, d)

    def obj(self, g):
        m, d = self.m, self.d
        s, t = m.geom_size[g] * 1000, m.geom_type[g]
        G = mujoco.mjtGeom
        shape = (self.bvh[g] if t == G.mjGEOM_MESH else fcl.Sphere(s[0]) if t == G.mjGEOM_SPHERE else
                 fcl.Capsule(s[0], 2 * s[1]) if t == G.mjGEOM_CAPSULE else fcl.Cylinder(s[0], 2 * s[1]) if t == G.mjGEOM_CYLINDER else
                 fcl.Box(*(2 * s)))
        return fcl.CollisionObject(shape, fcl.Transform(d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g] * 1000))

    def gap(self, A, B):
        """geom 묶음 사이 (최소 거리 mm, geom, geom). 겹치면 0. 경계 공으로 먼 짝을 거른다."""
        m, d = self.m, self.d
        pairs = sorted((np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) * 1000 - (m.geom_rbound[a] + m.geom_rbound[b]) * 1000, a, b)
                       for a in A for b in B)
        best = (np.inf, None, None)
        for low, a, b in pairs:
            if low >= best[0]:
                break
            oa, ob = self.obj(a), self.obj(b)
            hit = fcl.collide(oa, ob, fcl.CollisionRequest(), fcl.CollisionResult())
            dist = 0.0 if hit else fcl.distance(oa, ob, fcl.DistanceRequest(), fcl.DistanceResult())
            if dist < best[0]:
                best = (dist, m.geom(a).name, m.geom(b).name)
        return best


def posture(sc, name, key, q, gaze, role):
    sc.set(key, q)
    d, out = sc.d, dict(자세=name, 구실=role, 관절각_deg=list(map(float, q)))
    eye, scr = d.site("user_eye").xpos.copy(), d.site("panel_front").xpos.copy()
    n = -d.body("monitor").xmat.reshape(3, 3)[:, 1]                    # 화면 앞면 법선(사용자 쪽)
    out["눈_m"], out["화면중심_m"] = np.round(eye, 5).tolist(), np.round(scr, 5).tolist()
    if gaze is not None:
        v = scr - eye
        g = np.radians(gaze)
        line = np.array([0.0, np.cos(g), np.sin(g)])
        dist = float(np.linalg.norm(v))
        drop = CFG["standing"]["default_mm"] if key == "stand" else 0
        err = float(abs(v[2]+drop/1000)) if gaze == 0 else float(np.linalg.norm(v - (v @ line) * line))
        tilt = float(np.degrees(np.arctan2(-n[2], -n[1])))             # 수직 화면 0°, +는 화면 앞면이 아래를 봄
        off = float(np.degrees(np.arccos(np.clip(-n @ line, -1, 1))))  # 기준면과 화면이 이루는 각
        out |= dict(시선각_deg=gaze, 눈화면선각_deg=round(float(np.degrees(np.arctan2(v[2], v[1]))), 2),
                    R01_거리_mm=round(dist * 1000, 2), R01_판정="충족" if AL["min_m"] <= dist <= AL["max_m"] else "미충족",
                    R02_오차_mm=round(err * 1000, 2), R02_부호_mm=round(float(v[2] * np.cos(g) - v[1] * np.sin(g)) * 1000 + drop, 2),
                    R02_판정="충족" if err * 1000 <= AL["error_mm"] else "미충족",
                    화면기울기_deg=round(tilt, 2), R14_오차_deg=round(off, 2), R14_부호_deg=round(tilt - gaze, 2),
                    R14_판정="충족" if off <= TILT_TOL_DEG else "미충족")
    G = sc.geoms
    selfp = {f"{a}-{b}": sc.gap(G[a], G[b]) for a, b in itertools.combinations(ARM, 2)}
    out["자기충돌"] = [k for k, v in selfp.items() if v[0] <= 0]
    far = {k: v for k, v in selfp.items() if abs(ARM.index(k.split("-")[0]) - ARM.index(k.split("-")[1])) > 1}
    k = min(far, key=lambda x: far[x][0])
    out["자기최소_mm"], out["자기최소_짝"] = round(far[k][0], 2), f"{far[k][1]}–{far[k][2]}"
    moving = [g for b in ARM[1:] for g in G[b]]                          # 받침은 책상에 붙는 고정물이라 뺀다
    gaps = {k: sc.gap(moving, [g for b in bs for g in G[b] if sc.m.geom_contype[g] or k != "사람"]) for k, bs in GROUPS.items()}
    gaps["화면–책상"] = sc.gap(G["monitor"], G["desk"])
    out["간격_mm"] = {k: dict(mm=round(v[0], 2), 짝=f"{v[1]}–{v[2]}") for k, v in gaps.items()}
    item = min(ITEMS + ["책상"], key=lambda k: gaps[k][0])
    out["R08_최소_mm"], out["R08_대상"] = round(gaps[item][0], 2), item
    out["R08_판정"] = "충족" if gaps[item][0] >= SAFE["item_gap_m"] * 1000 else "미충족"
    out["R10_최소_mm"] = round(gaps["사람"][0], 2)
    out["R10_판정"] = "충족" if gaps["사람"][0] >= SAFE["person_gap_m"] * 1000 else "미충족"
    return out


def tof(sc):
    """거리 센서 2개: 화면 폭을 덮는 거리(광선)와 자세별 8 × 8 구역이 닿은 것."""
    m, d = sc.m, sc.d
    sc.set("sit", POSE["sit"])
    R = d.body("monitor").xmat.reshape(3, 3)
    bottom, top = [], []
    shell = m.geom("Monitor_Shell").id
    k = m.geom_dataid[shell]
    v = (m.mesh_vert[m.mesh_vertadr[k]:][:m.mesh_vertnum[k]] @ d.geom_xmat[shell].reshape(3, 3).T + d.geom_xpos[shell] - d.body("monitor").xpos) @ R
    lo, hi = v.min(0), v.max(0)                                         # 화면 껍데기(모니터 좌표, m)
    cams = [(d.cam(f"tof_item_{i}_cam").xpos - d.body("monitor").xpos) @ R for i in (1, 2)]
    half = np.tan(np.radians(m.camera("tof_item_1_cam").fovy[0] / 2))
    xs = np.linspace(lo[0], hi[0], 6121)                                # 0.1 mm 간격

    def cover(r):
        """껍데기 아랫면에서 r(m) 아래 가로줄(센서 앞뒤 자리)에서 보이는 점."""
        see = np.zeros((2, len(xs)), bool)
        for i, c in enumerate(cams):
            see[i] = np.abs(xs - c[0]) <= (c[2] - (lo[2] - r)) * half + 1e-9
        return see

    def row(r):
        see = cover(r)
        any_ = see.any(0)
        blind = ~any_
        mid = blind & (np.abs(xs) < abs(cams[0][0]))
        end = blind & (xs > cams[1][0])
        step = (xs[1] - xs[0]) * 1000
        return dict(거리_mm=round(r * 1000, 1), 한개폭_mm=round(2 * (cams[0][2] - lo[2] + r) * half * 1000, 1),
                    가운데빈틈_mm=round(mid.sum() * step, 1), 양끝빈틈한쪽_mm=round(end.sum() * step, 1), 덮는비율_pct=round(any_.mean() * 100, 1))
    full = next(r for r in np.arange(0.0, 0.5, 0.0001) if cover(r).any(0).all())
    # 창 테두리가 시야를 자르는지: 부채꼴 가장자리 광선을 자기 몸체까지 넣어 쏜다
    self_hit = 0
    for i in (1, 2):
        c = d.cam(f"tof_item_{i}_cam")
        X = c.xmat.reshape(3, 3)
        for a, b in itertools.product(np.linspace(-half, half, 25), repeat=2):
            u = X @ np.array([a, b, -1.0])
            gid = np.zeros(1, np.int32)
            t = mujoco.mj_ray(m, d, c.xpos + 1e-5 * u, u / np.linalg.norm(u), None, 1, -1, gid)
            self_hit += bool(t >= 0 and m.geom_bodyid[gid[0]] == m.body("monitor").id)
    zones = {}
    for name, key, q, *_ in CASES:
        sc.set(key, q)
        z = {}
        for i in (1, 2):
            c = d.cam(f"tof_item_{i}_cam")
            X, near, cnt = c.xmat.reshape(3, 3), {}, {}
            t0 = d.sensor(f"tof_item_{i}_zones").data.copy()
            for a, b in itertools.product((np.arange(8) - 3.5) / 4 * half, repeat=2):
                u = X @ np.array([a, b, -1.0])
                gid = np.zeros(1, np.int32)
                t = mujoco.mj_ray(m, d, c.xpos, u / np.linalg.norm(u), None, 1, m.body("monitor").id, gid)
                b_ = m.body(m.geom_bodyid[gid[0]]).name if 0 <= t <= 3.5 else "없음"
                cnt[b_] = cnt.get(b_, 0) + 1
                near[b_] = min(near.get(b_, 9), round(float(t), 3)) if b_ != "없음" else None
            ok = t0[t0 >= 0]
            z[f"tof_item_{i}"] = dict(가운데_m=round(float(d.sensor(f"tof_item_{i}").data[0]), 3), 구역최소_m=round(float(ok.min()), 3) if len(ok) else None,
                                      구역수=cnt, 가장가까운_m=near)
        ax = -d.cam("tof_item_1_cam").xmat.reshape(3, 3)[:, 2]
        zones[name] = dict(시선_수직아래에서_deg=round(float(np.degrees(np.arccos(-ax[2]))), 1), 센서높이_책상위_mm=round((d.cam("tof_item_1_cam").xpos[2] - 0.72) * 1000, 1), **z)
    return dict(폭전체_덮는_거리_mm=round(full * 1000, 1), 화면폭_mm=round((hi[0] - lo[0]) * 1000, 1), 거리별=[row(r) for r in (0.04, 0.05, 0.10, 0.20, 0.265)],
                창테두리_가림_광선수=self_hit, 자세별=zones,
                방법="장면 카메라 tof_item_1·2_cam(60° × 60°)의 위치·시야를 화면 좌표로 옮겨 화면 폭 0.1 mm 간격 점을 판정. 자세별 값은 8 × 8 구역 가운데 광선(mj_ray)")


def cameras(sc):
    """받침 앞 카메라(쉬는 자세 팔)와 화면 위 카메라(자세마다)가 보는 사람 부위. 광선과 판정은 scripts/check_base_lens.py와 같다."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import check_base_lens as L
    m, d, base, top = sc.m, sc.d, {}, {}
    for person in ("sit", "recline", "stand"):
        L.set_pose(m, d, "rest", person)
        r = {}
        for k, p in L.person_parts(d).items():
            b, body, az, el = L.look(m, d, d.cam("cam_base").xpos, CFG["base_camera"]["tilt_up_deg"], p, L.PERSON_BODIES)
            r[k] = dict(판정=L.verdict(b, body, az, el), 좌우_deg=round(az, 1), 위아래_deg=round(el, 1))
        base[person] = r
    for name, arm, person in (("앉기", "sit", "sit"), ("기대기", "recline", "recline"), ("서기", "stand", "stand"), ("쉬는 자세, 앉은 사람", "rest", "sit"),
                              ("쉬는 자세, 기댄 사람", "rest", "recline"), ("쉬는 자세, 선 사람", "rest", "stand")):
        L.set_pose(m, d, arm, person)
        c = d.cam("screen_cam")
        v = c.xmat.reshape(3, 3).T @ (d.site("user_eye").xpos - c.xpos)
        ang, half = np.degrees(np.arccos(-v[2] / np.linalg.norm(v))), m.camera("screen_cam").fovy[0] / 2
        vert = float(np.degrees(np.arctan2(v[1], -v[2])))
        top[name] = dict(눈까지_deg=round(float(ang), 1), 위아래_deg=round(vert, 1), 판정="시야 안" if ang <= half else "시야 밖", 세로반각_deg=float(half))
    return dict(받침카메라_쉬는자세=base, 화면위카메라_눈=top, 가정="받침 카메라 시야 120° × 90°, 화면 위 카메라 세로 시야 70°는 형번 미정 가정값")


def main():
    sc = Scene()
    j2 = (sc.d.body("link1").xpos[2] - 0.72) * 1000 if mujoco.mj_forward(sc.m, sc.d) is None else 0
    sc.set("recline", POSE["recline"])
    head = sc.d.body("person_user_head").xmat.reshape(3, 3)[:, 1].copy()
    rows = [posture(sc, *c) for c in CASES]
    out = dict(장면="scenes/desk_final.xml", 어깨높이_책상위_mm=round(float(j2), 2), mujoco=mujoco.__version__,
               기준=dict(R01="0.50~0.70 m", R02="±30 mm", R14="±10°", R08="물건·책상 40 mm 이상", R10="사람 50 mm 이상"),
               기대기_시선각=dict(deg=RECLINE_GAZE_DEG, 출처=GAZE_SOURCE, 장면_머리_기울기_deg=round(float(np.degrees(np.arctan2(head[2], head[1]))), 2)),
               잰_방법=dict(R01="user_eye site → panel_front site 직선거리(mj_forward)", R02="앉기는 두 site의 높이 차, 서기는 눈 아래 50 mm와의 높이 차, 기대기는 눈에서 32° 위로 그은 시선 선까지 수직 거리",
                          R14="monitor 몸체 앞면 법선과 기준면 법선 사이 각. 기대기는 시선(32° 위)에 수직인 면, 앉기·서기는 수직 화면",
                          간격="장면 메시 29개 삼각형과 책상·의자·물건·사람 geom 사이 FCL 최소 거리. 받침 몸체(책상에 붙음)는 책상·물건·사람 간격에서 뺌. 자기 최소는 이웃하지 않은 링크 짝, 자기충돌은 21쌍 모두"),
               자세=rows, 거리센서=tof(sc), 카메라=cameras(sc))
    Path(sys.argv[1]).write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    with open(sys.argv[2], "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["자세", "구실", "항목", "측정값", "단위", "기준", "판정", "잰 방법"])
        M = out["잰_방법"]
        for r in rows:
            h = [r["자세"], r["구실"]]
            if "R01_거리_mm" in r:
                w.writerow(h + ["R-01 눈–화면 거리", r["R01_거리_mm"], "mm", "500~700", r["R01_판정"], M["R01"]])
                w.writerow(h + ["R-02 기준선 오차", r["R02_오차_mm"], "mm", "30 이하", r["R02_판정"], M["R02"]])
                w.writerow(h + ["R-14 화면 기울기 오차", r["R14_부호_deg"], "°", "±10", r["R14_판정"], M["R14"]])
            w.writerow(h + ["자기 충돌", len(r["자기충돌"]), "쌍", "0", "충족" if not r["자기충돌"] else "미충족", M["간격"]])
            w.writerow(h + [f"자기 최소 간격({r['자기최소_짝']})", r["자기최소_mm"], "mm", "", "기록", M["간격"]])
            for k, v in r["간격_mm"].items():
                lim = 50 if k == "사람" else 40 if k in ITEMS + ["책상", "화면–책상"] else None
                w.writerow(h + [f"{k} 최소 간격({v['짝']})", v["mm"], "mm", f"{lim} 이상" if lim else "", ("충족" if v["mm"] >= lim else "미충족") if lim else "기록", M["간격"]])
    for r in rows:
        print({k: v for k, v in r.items() if k not in ("눈_m", "화면중심_m", "간격_mm")})
        print("   ", {k: v["mm"] for k, v in r["간격_mm"].items()}, r["간격_mm"]["사람"]["짝"])
    print(json.dumps(out["거리센서"], ensure_ascii=False))
    print(json.dumps(out["카메라"], ensure_ascii=False))
    print(out["기대기_시선각"], out["어깨높이_책상위_mm"])


if __name__ == "__main__":
    main()
