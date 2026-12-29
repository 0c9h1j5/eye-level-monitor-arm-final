"""최종 확인 장면(scenes/desk_final.xml)의 세 자세 그림과 시야 그림. 글자 있는 판과 없는 판(_plain)을 함께 만든다.

숫자와 판정은 measure_scene.py가 낸 measure.json에서 읽는다. 시야는 장면 카메라 자리에서 광선(mj_ray)을 쏴 가린 곳까지 그린다.
실행(저장소 밖 환경, pillow 필요): python scripts/final/scene_figures.py <measure.json> <그림 폴더>
"""
import json
import math
import os
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(ROOT / "scripts"))
from mjview import NAVY, ORANGE700, View  # noqa: E402

M = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
OUT = Path(sys.argv[2])
OUT.mkdir(parents=True, exist_ok=True)
FD = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
def font(s, b=False):
    if sys.platform == "darwin":
        return ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", s, index=6 if b else 0)
    return ImageFont.truetype(str(FD / ("malgunbd.ttf" if b else "malgun.ttf")), s)
TEXT = (17, 17, 17)
BLUE, ORANGE, SKY700 = (30, 120, 190), (255, 138, 31), (53, 107, 130)
LINE, EYE = (0.0, 0.17, 0.23, 1.0), (0.21, 0.42, 0.51, 1.0)
ROW = {r["자세"]: r for r in M["자세"]}
PW, PH = 784, 560
v = View(ROOT / "scenes/desk_final.xml", PW, PH)
m, d = v.m, v.d
v.opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0     # 거리 센서 광선 자동 표시(노란 선)를 끄고 시야를 따로 그린다
v.opt.sitegroup[:] = 0                                   # 눈·어깨 표식 점을 숨긴다


def pose(arm, person=None):
    q = ROW[arm]["관절각_deg"]
    v.set({"앉기": "sit", "기대기": "recline", "서기": "stand", "서기(영상 각)": "stand", "쉬는 자세": "rest"}[arm] if person is None else person, q)


def shot(look, height, az, el, w=PW, h=PH, fovy=12.0, extra=(), ghost=False):
    """그림과 장면 점 → 화면 점 함수."""
    if (v.w, v.h) != (w, h):
        v.resize(w, h)
    dist = height / (2 * math.tan(math.radians(fovy / 2)))
    v.look(look, dist, az, el, fovy=fovy)
    save = m.geom_rgba.copy(), m.geom_matid.copy()
    if ghost:                                              # 앞에서 볼 때 사람을 비쳐 보이게
        for g in range(m.ngeom):
            b = m.body(m.geom_bodyid[g]).name
            if b.startswith(("person", "chair")):
                c = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
                m.geom_rgba[g] = [*c[:3], 0.0 if b.startswith("chair") else 0.22]
                m.geom_matid[g] = -1
    im = Image.fromarray(v.render(extra))
    m.geom_rgba[:], m.geom_matid[:] = save
    a, e = math.radians(az), math.radians(el)
    f = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u, eye = np.cross(r, f), np.asarray(look, float) - dist * f
    k = h / 2 / math.tan(math.radians(fovy / 2))

    def proj(p):
        q = np.asarray(p, float) - eye
        z = q @ f
        return (w / 2 + k * (q @ r) / z, h / 2 - k * (q @ u) / z)
    return im, proj


def blend(im, polys):
    """[(점들, 색, 투명도)] 반투명 다각형."""
    base = im.convert("RGBA")
    for pts, col, alpha in polys:
        if len(pts) > 2:
            L = Image.new("RGBA", im.size, (0, 0, 0, 0))
            ImageDraw.Draw(L).polygon(pts, fill=(*col, alpha))
            base = Image.alpha_composite(base, L)
    return base.convert("RGB")


def dashed(dr, a, b, col, w=3, on=12, off=8):
    a, b = np.array(a), np.array(b)
    n = np.linalg.norm(b - a)
    for s in np.arange(0, n, on + off):
        dr.line([tuple(a + (b - a) * s / n), tuple(a + (b - a) * min(s + on, n) / n)], fill=col, width=w)


def ray(o, u, exclude, far, skip=()):
    """o에서 u 방향으로 처음 닿는 거리와 몸체. skip 몸체는 지나친다."""
    u = u / np.linalg.norm(u)
    t0, gid = 0.0, np.zeros(1, np.int32)
    for _ in range(12):
        t = mujoco.mj_ray(m, d, o + u * t0, u, None, 1, m.body(exclude).id, gid)
        if t < 0 or t0 + t > far:
            return far, ""
        b = m.body(m.geom_bodyid[gid[0]]).name
        if not b.startswith(skip) if skip else True:
            return t0 + t, b
        t0 += t + 1e-4
    return far, ""


def fan(cam, half, axis, far, exclude, skip=()):
    """카메라 가운데 면에서 광선 부채꼴. axis 0은 좌우 면, 1은 위아래 면. (광선이 닿은 점들, 막히지 않았을 때 끝점들)"""
    c = d.cam(cam)
    X, o, hit, free = c.xmat.reshape(3, 3), c.xpos.copy(), [], []
    for a in np.radians(np.linspace(-half, half, 241)):
        u = np.zeros(3)
        u[axis], u[2] = math.sin(a), -math.cos(a)
        t, _ = ray(o, X @ u, exclude, far, skip)
        hit.append(o + X @ u * t)
        free.append(o + X @ u * far)
    return o, hit, free


def draw_fan(im, proj, cam, half, axis, far, exclude, skip=()):
    o, hit, free = fan(cam, half, axis, far, exclude, skip)
    P = lambda L: [proj(p) for p in L]
    im = blend(im, [(P(hit) + P(free)[::-1], ORANGE, 60), ([proj(o)] + P(hit), BLUE, 85)])
    dr = ImageDraw.Draw(im)
    for e in (free[0], free[-1]):
        dashed(dr, proj(o), proj(e), SKY700, 2, 8, 6)
    x, y = proj(o)
    dr.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(200, 60, 0), outline=(255, 255, 255))
    return im


def plane_map(im, proj, cam, half_w, half_h, y, exclude, skip):
    """앞에서 보기: y 평면(사람 자리)에서 시야 안 점을 보임(파랑)·가림(주황)으로 칠한다. half_w가 None이면 원뿔 half_h."""
    c = d.cam(cam)
    X, o, n = c.xmat.reshape(3, 3), c.xpos.copy(), 0.008
    polys = {True: [], False: []}
    for x in np.arange(-1.2, 1.2, n):
        for z in np.arange(0.35, 2.1, n):
            q = np.array([x, y, z]) - o
            a = X.T @ q
            if a[2] >= 0:
                continue
            tx, ty = abs(a[0] / a[2]), abs(a[1] / a[2])
            if (ty > math.tan(math.radians(half_h)) or tx > math.tan(math.radians(half_w))) if half_w else math.hypot(tx, ty) > math.tan(math.radians(half_h)):
                continue
            L = np.linalg.norm(q)
            t, b = ray(o, q, exclude, L, skip)
            polys[t >= L - 1e-6].append([proj([x + i * n / 2, y, z + j * n / 2]) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    base = im.convert("RGBA")
    for ok, col, alpha in ((True, BLUE, 80), (False, ORANGE, 95)):
        L = Image.new("RGBA", im.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(L)
        for p in polys[ok]:
            dr.polygon(p, fill=(*col, alpha))
        base = Image.alpha_composite(base, L)
    im = base.convert("RGB")
    x, yy = proj(o)
    ImageDraw.Draw(im).ellipse([x - 5, yy - 5, x + 5, yy + 5], fill=(200, 60, 0), outline=(255, 255, 255))
    return im


def caption(im, lines, h, size=21):
    W, H = im.size
    C = Image.new("RGB", (W, H + h), (255, 255, 255))
    C.paste(im, (0, 0))
    dr, y = ImageDraw.Draw(C), H + 8
    for i, t in enumerate(lines):
        t, col = t if isinstance(t, tuple) else (t, TEXT)
        fs = font(size + 6, True) if i == 0 else font(size)
        t = t.replace("\u2212", "-")
        w = dr.textlength(t, font=fs)
        assert w <= W - 20, (t, w, W)
        dr.text((14, y), t, font=fs, fill=col)
        y += (size + 6 if i == 0 else size) + 12
    assert y <= H + h + 6, (lines[0], y, H + h)
    return C


def sheet(title, panels, foot, name, cols=2):
    pw, ph = panels[0].size
    rows = math.ceil(len(panels) / cols)
    W = cols * pw + (cols + 1) * 8
    H = (90 if title else 0) + rows * (ph + 8) + 8 + (len(foot) * 36 + 30 if foot else 0)
    S = Image.new("RGB", (W, H), (255, 255, 255))
    dr = ImageDraw.Draw(S)
    top = 90 if title else 0
    if title:
        dr.text((24, 18), title, font=font(40, True), fill=TEXT)
    for i, im in enumerate(panels):
        S.paste(im, (8 + i % cols * (pw + 8), top + 8 + i // cols * (ph + 8)))
    for i, t in enumerate(foot or []):
        assert dr.textlength(t, font=font(24)) <= W - 40, t
        dr.text((24, top + rows * (ph + 8) + 22 + i * 36), t.replace("\u2212", "-"), font=font(24), fill=TEXT)
    save(S, name)


def save(im, name):
    im.save(OUT / name, optimize=True)
    print("저장", name, im.size, flush=True)


# ---------- 세 자세
def side(name, w=PW, h=PH):
    pose(name)
    e, s = v.site("user_eye"), v.site("panel_front")
    r = ROW[name]
    extra = [("dot", e, None, 0.016, EYE), ("dot", s, None, 0.012, (1.0, 0.54, 0.12, 1))]
    im, P = shot([0, -0.12, 1.12], 1.55, 0, -4, w, h, extra=extra if name != "쉬는 자세" else ())
    if name == "쉬는 자세":
        return im
    k = w / PW
    dr = ImageDraw.Draw(im)
    g = math.radians(r["시선각_deg"])
    L = np.linalg.norm(s - e)
    drop = 0.05 if name == "서기" else 0.0
    dashed(dr, P(e - [0, 0, drop]), P(e - [0, 0, drop] + (L + 0.10) * np.array([0, math.cos(g), math.sin(g)])), SKY700, round(3 * k), 12 * k, 8 * k)   # 시선 기준선
    dr.line([P(e), P(s)], fill=NAVY, width=round(3 * k))                                                                # 눈 → 화면 중심
    up = np.array([0, -math.sin(g), math.cos(g)])                                                                      # R-14 기준면
    dashed(dr, P(s - 0.25 * up), P(s + 0.25 * up), (200, 60, 0) if r["R14_판정"] == "미충족" else (90, 90, 90), round(3 * k), 7 * k, 6 * k)
    return im


def pose_lines(name):
    r = ROW[name]
    if name == "쉬는 자세":
        g = r["간격_mm"]
        return ["쉬는 자세", f"화면–책상 {g['화면–책상']['mm']:.1f} mm · 화면–받침 패드 {r['자기최소_mm']:.2f} mm(면 접촉)",
                f"사람 {g['사람']['mm']:.0f} mm(50 이상) · 물건 {min(g[k]['mm'] for k in ('머그컵', '노트북', '스피커', '키보드')):.0f} mm(40 이상) · 충돌 없음",
                "R-01·02·14 판정 대상 아님", "J2 / J3 / J4 = +20.0 / +56.6 / +0.0°"]
    c = lambda k: ORANGE700 if r[k] == "미충족" else TEXT
    q = r["관절각_deg"]
    bad = [k[:3] for k in ("R01_판정", "R02_판정", "R14_판정") if r[k] == "미충족"]
    head = name + (" · R-" + "·".join(b[1:] for b in bad) + " 미충족" if bad else " · R-01·02·14 충족")
    ref = "시선 32°에 수직인 면" if name == "기대기" else "수직 화면"
    hit = "충돌 없음" if not r["자기충돌"] and min(x["mm"] for x in r["간격_mm"].values()) > 0 else "충돌 있음"
    return [(head, ORANGE700 if bad else TEXT),
            (f"R-01 눈–화면 중심 {r['R01_거리_mm']:.1f} mm (500~700) {r['R01_판정']}", c("R01_판정")),
            (f"R-02 {'시선 선에서 벗어남' if name == '기대기' else '눈 아래 50 mm 기준 오차' if name == '서기' else '눈–화면 중심 높이 차'} {r['R02_오차_mm']:.1f} mm (±30) {r['R02_판정']}", c("R02_판정")),
            (f"R-14 기울기 오차 {r['R14_부호_deg'] + 0.0:+.1f}° (±10°, 기준 {ref}) {r['R14_판정']}".replace("-0.0°", "0.0°").replace("+0.0°", "0.0°"), c("R14_판정")),
            f"J2 / J3 / J4 = {q[1]:+.1f} / {q[2]:+.1f} / {q[3]:+.1f}° · {hit} · 사람 {r['R10_최소_mm']:.0f} mm"]


def fig_poses():
    names = ["앉기", "기대기", "서기", "쉬는 자세"]
    ims = [side(n) for n in names]
    ref = ROW["서기(영상 각)"]
    foot = ["왼쪽 = 책상 뒤(팔), 오른쪽 = 사용자. 실선 = 눈에서 화면 앞면 중심, 긴 점선 = 자세별 기준선, 짧은 점선 = R-14 기준면.",
            f"서기 장면 각에서 기울기 오차 {ROW['서기']['R14_부호_deg']:+.1f}° · R-14 {ROW['서기']['R14_판정']}.",
            f"참고: 서기 영상 각(-16 / -41.7 / +48°)은 이 장면에서 거리 {ref['R01_거리_mm']:.2f} mm(R-01 {ref['R01_판정']}), 기울기 {ref['R14_부호_deg']:+.1f}°(R-14 {ref['R14_판정']}).",
            "최종 높이(어깨 책상 위 233.5 mm) 장면에서 잰 운동학 값. 책상 0.72 m, 걸쇠 안쪽면 설치. 처짐·강도는 보지 않는다."]
    sheet("최종 외형 · 최종 높이 장면의 세 자세", [caption(i, pose_lines(n), 190) for i, n in zip(ims, names)], foot, "pose_sheet.png")
    sheet(None, ims, None, "pose_sheet_plain.png")
    for n, f in (("앉기", "sit"), ("기대기", "recline"), ("서기", "stand")):
        im = side(n, 1600, 1143)
        save(im, f"pose_{f}_plain.png")
        save(caption(im, pose_lines(n), 330, 40), f"pose_{f}.png")


# ---------- 시야
SIDE = dict(look=[0, -0.18, 1.06], height=1.35, az=0, el=0)
FRONT = dict(look=[0, 0, 1.06], height=1.35, az=90, el=0)
PERSON = ("person", "chair")


def fig_fov():
    P, T = [], []
    T0 = M["거리센서"]
    gap = {r["거리_mm"]: r for r in T0["거리별"]}
    top, base = M["카메라"]["화면위카메라_눈"], M["카메라"]["받침카메라_쉬는자세"]
    hs = T0["자세별"]["앉기"]["센서높이_책상위_mm"]

    pose("앉기")
    im, p = shot(**SIDE)
    P.append(draw_fan(im, p, "tof_item_1_cam", 30, 1, 0.9, "monitor"))
    T.append(["거리 센서 2개 · 앉기 · 옆", f"화면 아랫면에서 아래로 60°, 책상 위 {hs:.0f} mm 자리", "파랑 = 보임, 주황 = 책상·물건에 막힌 뒤쪽(사각)"])
    im, p = shot(**FRONT, ghost=True)
    for i in (1, 2):
        im = draw_fan(im, p, f"tof_item_{i}_cam", 30, 0, 0.5, "monitor", PERSON)
    # 화면 폭 안에서 두 센서가 못 보는 삼각형(가운데와 양 끝)
    R, o = d.body("monitor").xmat.reshape(3, 3), d.body("monitor").xpos
    c1, c2 = d.cam("tof_item_1_cam").xpos, d.cam("tof_item_2_cam").xpos
    dn, r0 = -R[:, 2], T0["폭전체_덮는_거리_mm"] / 1000
    x = R[:, 0]
    tri = [[c1, c2, (c1 + c2) / 2 + dn * r0], [c1, c1 - x * 0.153, c1 - x * 0.153 + dn * r0], [c2, c2 + x * 0.153, c2 + x * 0.153 + dn * r0]]
    im = blend(im, [([p(q) for q in t], (220, 50, 30), 110) for t in tri])
    P.append(im)
    T.append(["거리 센서 2개 · 앉기 · 앞(사용자 쪽에서)", f"화면 폭 612 mm를 모두 덮는 거리 {T0['폭전체_덮는_거리_mm']:.0f} mm, 빨강 = 그 안의 빈틈",
              f"50 mm 아래: 가운데 {gap[50.0]['가운데빈틈_mm']:.0f} mm, 양 끝 한쪽 {gap[50.0]['양끝빈틈한쪽_mm']:.0f} mm가 빈다"])

    pose("쉬는 자세")
    im, p = shot(**SIDE)
    P.append(draw_fan(im, p, "cam_base", 45, 1, 1.0, "arm_base"))
    T.append(["받침 앞 카메라 · 쉬는 자세 · 옆", "세로 시야 90°(가정), 렌즈 축 위 15.8°, 책상 위 63.8 mm", "앉은 사람의 목·가슴은 보이고 눈은 화면에 가린다"])
    im, p = shot(**FRONT, ghost=True)
    P.append(plane_map(im, p, "cam_base", 60, 45, d.site("user_eye").xpos[1], "arm_base", PERSON))
    s = base["sit"]
    T.append(["받침 앞 카메라 · 쉬는 자세 · 앞(앉은 사람 눈 자리의 면)", "가로 120° × 세로 90°(가정). 파랑 = 보임, 주황 = 화면·물건에 가림",
              "보임: " + ", ".join(k for k in s if s[k]["판정"] == "보임") + " / 가림: " + ", ".join(k for k in s if s[k]["판정"] != "보임")])

    pose("앉기")
    im, p = shot(**SIDE)
    P.append(draw_fan(im, p, "screen_cam", 35, 1, 1.0, "monitor"))
    T.append(["화면 위 카메라 · 앉기 · 옆", "아래 18°, 세로 시야 70° 가정, 장착 미확인", f"앉은 사람 눈까지 {top['앉기']['눈까지_deg']:.1f}°로 시야 안"])
    im, p = shot(**FRONT, ghost=True)
    P.append(plane_map(im, p, "screen_cam", None, 35, d.site("user_eye").xpos[1], "monitor", PERSON))
    T.append(["화면 위 카메라 · 앉기 · 앞(앉은 사람 눈 자리의 면)", "가로 시야는 정해지지 않아 세로 반각 35° 원뿔로 그림",
              f"눈까지 앉기 {top['앉기']['눈까지_deg']:.1f}°, 기대기 {top['기대기']['눈까지_deg']:.1f}°, 서기 {top['서기']['눈까지_deg']:.1f}°(반각 35°, 서기 여유 {35 - top['서기']['눈까지_deg']:.1f}°)"])

    pose("쉬는 자세")
    im, p = shot(**SIDE)
    P.append(draw_fan(im, p, "screen_cam", 35, 1, 0.9, "monitor"))
    T.append(["화면 위 카메라 · 쉬는 자세 · 옆", "렌즈 축이 아래로 94.6°를 봄", (f"앉은 사람 눈까지 {top['쉬는 자세, 앉은 사람']['눈까지_deg']:.1f}°로 시야 밖(사각)", ORANGE700)])
    im, p = shot(**SIDE)
    P.append(draw_fan(im, p, "tof_item_1_cam", 30, 1, 0.9, "monitor"))
    T.append(["거리 센서 2개 · 쉬는 자세 · 옆", "센서가 책상 뒤쪽(받침 쪽)을 향함", ("화면 앞면 아래 책상 위 물건과 사람은 보지 못함(사각)", ORANGE700)])
    assert all(top[k]["판정"] == "시야 안" for k in ("앉기", "기대기", "서기"))
    foot = ["시야는 최종 높이 장면의 카메라 자리에서 광선을 쏴 그렸다. 옆 그림은 센서 가운데를 지나는 세로 면이다.",
            "앞 그림은 사람을 비쳐 보이게 하고 의자를 지웠다. 앞 그림의 가림은 팔·화면·책상·물건만 본다.",
            "거리 센서는 VL53L7CX(60° × 60°). 카메라 두 대는 형번이 정해지기 전이라 시야가 가정값이다."]
    sheet("센서와 카메라의 시야와 사각 · 최종 높이 장면", [caption(i, t, 118) for i, t in zip(P, T)], foot, "fov_sheet.png")
    sheet(None, P, None, "fov_sheet_plain.png")


# ---------- 카메라가 실제로 보는 화면
def cam_view(cam, w, h):
    if (v.w, v.h) != (w, h):
        v.resize(w, h)
    keep = v.cam
    v.cam = mujoco.MjvCamera()
    v.cam.type, v.cam.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, m.camera(cam).id
    im = Image.fromarray(v.render())
    v.cam = keep
    return im


def fig_cams():
    import check_base_lens as L
    P, T, H = [], [], round(PW * 1000 / 1732)
    base, top = M["카메라"]["받침카메라_쉬는자세"], M["카메라"]["화면위카메라_눈"]
    for key, kor in (("sit", "앉기"), ("recline", "기대기"), ("stand", "서기")):
        pose("쉬는 자세", key)
        big = cam_view("cam_base", 1732, 1000)
        save(big, f"cam_base_rest_{key}_plain.png")
        s = base[key]
        yes = [k for k in s if s[k]["판정"] == "보임"]
        no = [k for k in s if s[k]["판정"] != "보임"]
        P.append(big.resize((PW, H), Image.LANCZOS))
        T.append([f"받침 앞 카메라 · 팔 쉬는 자세 · 사람 {kor}", "보임: " + (", ".join(yes) or "판정 점은 없음(몸통 아래쪽과 다리만 보임)"), ("가림: " + ", ".join(no), ORANGE700 if no else TEXT)])
        pose(kor)
        big = cam_view("screen_cam", 1333, 1000)
        save(big, f"cam_screen_{key}_plain.png")
        pad = Image.new("RGB", (PW, H), (235, 238, 241))
        w = round(H * 4 / 3)
        pad.paste(big.resize((w, H), Image.LANCZOS), ((PW - w) // 2, 0))
        P.append(pad)
        t = top[kor]
        T.append([f"화면 위 카메라 · {kor}", f"눈까지 렌즈 축에서 {t['눈까지_deg']:.1f}° (세로 반각 35°) {t['판정']}", "세로 70°는 장면 가정값, 가로 비율 4:3은 그림용"])
    foot = ["왼쪽은 가로 120° × 세로 90°(형번 미정 가정값)로 뽑은 그림이라 가장자리가 늘어나 보인다.",
            "보임·가림은 렌즈에서 부위 가운데 점까지 쏜 광선 판정이다. 손은 장면에 없어 어깨 앞 0.20 m 점으로 가정했다."]
    sheet("최종 높이 장면에서 계산한 카메라별 예상 시야", [caption(i, t, 118) for i, t in zip(P, T)], foot, "camera_views.png")
    sheet(None, P, None, "camera_views_plain.png")


for f in (fig_poses, fig_fov, fig_cams):
    f()
