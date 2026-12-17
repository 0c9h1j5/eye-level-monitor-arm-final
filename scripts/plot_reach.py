"""외형 4차 닿는 범위 그림(옆에서 본 y–z). 작성 최현준.

models/monitor_arm_v4.xml의 팔로, x = 0 면(사람 앞 가운데)의 y–z 격자점(40 mm 간격)마다 화면을 수직으로 세워 사람 쪽을 똑바로 보게 한 자세로
역기구학을 풀고(`check_reach.Reach.solve`, 시작점 여러 개, 관절 한계는 모델 그대로), 모니터·모니터암과 책상·물건 40 mm(R-08)·팔-모니터 겹침 조건
(`check_reach`와 같은 조건)을 지키며 실제로 닿는 점만 칸으로 칠한다(볼록 껍질로 메우지 않는다). 사람(R-10)은 자세마다 달라 칸에 넣지 않는다.
노란 X = 외형 4차 확정 목표 5곳: 확정 자세(keyframe 관절각)에서 잰 화면 가운데 위치. 점 = 눈, 회색선 = 눈→화면 가운데.
기대기 화면은 32° 눕혀 있어 수직 화면 기준의 칸과 정확히 같은 조건이 아니다(목표 점은 확정 자세에서 읽으므로 모델과 맞는다).
사용: uv run python scripts/plot_reach.py [models/monitor_arm_v4.xml] [docs/img/generated/plot_reach/reach_v4.png]
"""
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as cr  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
SC = 560          # px per m
Y0, Z0 = -0.95, 0.55   # 그림 왼쪽 아래 모서리(m)
W, H = 1420, 760
FONT = "/System/Library/Fonts/AppleSDGothicNeo.ttc"
LABEL_OFFSET = {"sit": (-120, -34), "lean": (16, -8), "recline": (-142, -34), "stand": (16, -30), "head_forward": (-30, 24)}   # X에서 이름표까지(px)
KO = {"sit": "앉기", "lean": "숙이기", "recline": "기대기", "stand": "서기", "head_forward": "거북목"}


def region(model_path, seed=0):
    """x = 0 면의 격자점마다 역기구학(화면이 사람 쪽을 똑바로 봄)을 풀어, 간격 조건(R-08·겹침)을 지키며 닿는 격자점 목록(y, z)."""
    r = cr.Reach(model_path)
    r.set_person("sit")
    rng = np.random.default_rng(seed)
    q_last = r.m.key_qpos[r.key["sit"]][:6].copy()
    pts = []
    for y in np.arange(-0.90, 0.51, 0.04):
        for z in np.arange(0.70, 1.91, 0.04):
            tg = np.array([0.0, y, z])
            Rt = r.target_rot(tg - np.array([0, 1.0, 0]), tg)
            starts = [q_last] + [rng.uniform(r.lim[:, 0], r.lim[:, 1]) for _ in range(24)]
            for s in starts:
                q, ep, ang = r.solve(s, tg, Rt, iters=200)
                if ep < cr.POS_TOL and ang < cr.ROT_TOL:
                    c = r.clearances(q)
                    if not r.violation({k: c[k] for k in ("R-08", "겹침")}):
                        pts.append((y, z))
                        q_last = q
                        break
    return pts


def poses(model_path):
    """확정 자세 5개: 눈 위치, 화면 가운데 위치(keyframe 관절각), 눈–화면 거리(m), 간격 위반 여부."""
    r = cr.Reach(model_path)
    out = []
    for k in cr.KEYS:
        o = cr.check_pose(r, k)
        r.d.qpos[:6] = o["q"]
        mujoco.mj_kinematics(r.m, r.d)
        out.append({"key": k, "eye": o["eye"], "screen": r.d.site_xpos[r.site].copy(), "dist": o["actual_dist_m"], "bad": bool(r.violation(o["clear"]))})
    return out


def main(model, out):
    pts = region(model)
    ps = poses(model)
    inside = {p["key"]: any(abs(p["screen"][1] - y) <= 0.02 and abs(p["screen"][2] - z) <= 0.02 for y, z in pts) for p in ps}
    print("닿는 격자점 수", len(pts), "· 목표가 칸 안:", inside)
    img = Image.new("RGB", (W, H), (250, 250, 250))
    dr = ImageDraw.Draw(img)
    f, fs = ImageFont.truetype(FONT, 20), ImageFont.truetype(FONT, 16)
    P = lambda y, z: (int((y - Y0) * SC) + 40, int(H - 60 - (z - Z0) * SC))
    for z in np.arange(0.6, 1.79, 0.2):
        dr.line([P(Y0, z), P(Y0 + 1.9, z)], fill=(230, 230, 230))
        dr.text((6, P(Y0, z)[1] - 9), f"{z:.1f}", font=fs, fill=(120, 120, 120))
    for y in np.arange(-0.8, 0.61, 0.2):
        dr.line([P(y, Z0), P(y, 1.85)], fill=(230, 230, 230))
        dr.text((P(y, Z0)[0] - 14, H - 52), f"{y:+.1f}".replace("-0.0", "0.0").replace("+0.0", "0.0"), font=fs, fill=(120, 120, 120))
    dr.text((W // 2 - 60, H - 28), "y (m)  → 화면 쪽", font=fs, fill=(80, 80, 80))
    dr.text((6, 24), "z (m)", font=fs, fill=(80, 80, 80))
    # 책상, 물건(scenes/desk.xml 치수)
    dr.rectangle([P(-0.35, 0.72), P(0.35, 0.69)], fill=(184, 140, 92))
    dr.text((P(-0.33, 0.70)[0], P(-0.33, 0.69)[1] + 4), "책상", font=fs, fill=(120, 90, 60))
    for name, (y0, y1, z1) in {"머그": (0.06, 0.14, 0.84), "노트북": (-0.08, 0.14, 0.74), "스피커": (0.16, 0.24, 0.87), "키보드": (-0.215, -0.085, 0.75)}.items():
        dr.rectangle([P(y0, z1), P(y1, 0.72)], fill=(130, 130, 140), outline=(70, 70, 80))
        if name in ("머그", "스피커"):
            dr.text((P(y0, z1)[0] - 4, P(y0, z1)[1] - 20), name, font=fs, fill=(70, 70, 80))
    dr.text((P(-0.215, 0.75)[0], P(-0.215, 0.75)[1] - 20), "키보드", font=fs, fill=(70, 70, 80))
    half = 0.02 * SC
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    ld = ImageDraw.Draw(layer)
    for y, z in pts:
        x0, y0 = P(y, z)
        ld.rectangle([x0 - half, y0 - half, x0 + half, y0 + half], fill=(0, 150, 150, 90))
    img.paste(layer, (0, 0), layer)
    dr = ImageDraw.Draw(img)
    for p in ps:
        eye, sc = p["eye"], p["screen"]
        ex, ey = P(eye[1], eye[2])
        cx, cy = P(sc[1], sc[2])
        dr.line([(ex, ey), (cx, cy)], fill=(200, 200, 200))
        dr.ellipse([ex - 4, ey - 4, ex + 4, ey + 4], fill=(90, 90, 90))
        dr.line([cx - 9, cy - 9, cx + 9, cy + 9], fill=(235, 190, 0), width=4)
        dr.line([cx - 9, cy + 9, cx + 9, cy - 9], fill=(235, 190, 0), width=4)
        ox, oy = LABEL_OFFSET[p["key"]]
        txt = f"{KO[p['key']]} {p['dist'] * 1000:.0f} mm"
        bb = dr.textbbox((cx + ox, cy + oy), txt, font=fs)
        dr.rectangle([bb[0] - 3, bb[1] - 2, bb[2] + 3, bb[3] + 2], fill=(250, 250, 250), outline=(215, 215, 215))
        dr.text((cx + ox, cy + oy), txt, font=fs, fill=(60, 60, 60))
    lx, ly = 1000, 60
    dr.rectangle([lx - 6, ly - 8, lx + 400, ly + 124], fill=(255, 255, 255), outline=(200, 200, 200))
    dr.text((lx, ly), "외형 4차: 화면 가운데가 닿는 곳(옆에서)", font=f, fill=(30, 30, 30))
    dr.rectangle([lx, ly + 32, lx + 22, ly + 54], fill=(150, 210, 210), outline=(0, 150, 150))
    dr.text((lx + 30, ly + 28), "닿는 격자점(화면 수직, R-08·겹침 지킴)", font=fs, fill=(0, 120, 120))
    dr.line([lx, ly + 66, lx + 14, ly + 80], fill=(235, 190, 0), width=4); dr.line([lx, ly + 80, lx + 14, ly + 66], fill=(235, 190, 0), width=4)
    dr.text((lx + 24, ly + 62), "확정 목표 5곳(숫자 = 눈–화면 거리)", font=fs, fill=(60, 60, 60))
    dr.text((lx, ly + 86), f"점=눈 회색선=눈→화면 · MuJoCo {mujoco.__version__} · {Path(model).name}", font=fs, fill=(110, 110, 110))
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    img.save(out)
    print("저장", out)


if __name__ == "__main__":
    a = sys.argv[1:]
    main(a[0] if a else str(ROOT / "models/monitor_arm_v4.xml"), a[1] if len(a) > 1 else str(ROOT / "docs/img/generated/plot_reach/reach_v4.png"))
