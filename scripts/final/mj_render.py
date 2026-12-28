"""Render MuJoCo images/videos of the final exterior model from the results JSON.
Usage: python mj_render.py <repo_dir> <results.json> <out_dir>"""
import json, math, sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import imageio.v2 as imageio
sys.path.insert(0, str(Path(__file__).parent))
from mjview import View, ORANGE700

TEXT = (17, 17, 17)
LIGHT = (221, 221, 221)

MJ, RES, OUT = (Path(a) for a in sys.argv[1:4])
OUT.mkdir(parents=True, exist_ok=True); (OUT / "images").mkdir(exist_ok=True); (OUT / "video").mkdir(exist_ok=True)
R = json.loads(RES.read_text(encoding="utf-8"))
P = R["poses"]["clamp_inner_134"]
# 한글 글꼴: 환경 변수 MJ_FONT·MJ_FONT_BOLD가 있으면 그것을, 없으면 운영체제 기본 한글 글꼴을 찾는다.
import os
_CANDIDATES = [("Fonts/malgun.ttf", "Fonts/malgunbd.ttf"),
               ("/System/Library/Fonts/AppleSDGothicNeo.ttc", "/System/Library/Fonts/AppleSDGothicNeo.ttc"),
               ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")]


def _find_font():
    if os.environ.get("MJ_FONT"):
        return os.environ["MJ_FONT"], os.environ.get("MJ_FONT_BOLD", os.environ["MJ_FONT"])
    windir = os.environ.get("WINDIR", "")
    for reg, bold in _CANDIDATES:
        if reg.startswith("Fonts/"):
            reg, bold = os.path.join(windir, reg), os.path.join(windir, bold)
        if os.path.exists(reg):
            return reg, bold
    raise SystemExit("한글 글꼴을 찾지 못했다. MJ_FONT 환경 변수로 글꼴 파일을 지정한다.")


FONT, FONTB = _find_font()
f = lambda s, b=False: ImageFont.truetype(FONTB if b else FONT, s)
LINE = (0.0, 0.17, 0.23, 1.0); EYE = (0.21, 0.42, 0.51, 1.0)
VAR = R.get("variant", "final")


def wrap(dr, text, font, maxw):
    """Wrap at spaces so numbers are never split."""
    out, line = [], ""
    for w in text.split(" "):
        t = (line + " " + w).strip()
        if dr.textlength(t, font=font) <= maxw:
            line = t
        else:
            out.append(line); line = w
    return out + ([line] if line else [])
v = View(MJ / "scenes/desk_final.xml", 1600, 1200)


def eye_line():
    e, s = v.site("user_eye"), v.site("panel_front")
    return [("line", e, s, 0.004, LINE), ("dot", e, None, 0.016, EYE), ("dot", s, None, 0.010, LINE)]


def tele(lookat, height, az, el, w, h, fovy=12.0):
    d = height / (2 * math.tan(math.radians(fovy / 2)))
    v.resize(w, h) if (v.w, v.h) != (w, h) else None
    v.look(lookat, d, az, el, fovy=fovy)


def label(dr, xy, lines, size=26, pad=10, color=TEXT):
    x, y = xy
    for i, t in enumerate(lines):
        fs = f(size + 8, True) if i == 0 else f(size)
        col = color
        if isinstance(t, tuple):
            t, col = t
        bb = dr.textbbox((0, 0), t.replace("\u2212", "-"), font=fs)
        dr.rounded_rectangle([x, y, x + bb[2] + 2 * pad, y + bb[3] + pad + 4], 8, fill=(255, 255, 255))
        dr.text((x + pad, y + 2), t.replace("\u2212", "-"), font=fs, fill=col)
        y += bb[3] + pad + 12
    return y


def captioned(im, lines, h, size=21):
    W, H = im.size
    C = Image.new("RGB", (W, H + h), (255, 255, 255)); C.paste(im, (0, 0)); dr = ImageDraw.Draw(C)
    y = H + 8; x = 14
    for i, t in enumerate(lines):
        col = TEXT
        if isinstance(t, tuple):
            t, col = t
        fs = f(size + 6, True) if i == 0 else f(size)
        dr.text((x, y), t.replace("\u2212", "-"), font=fs, fill=col)
        y += (size + 6 if i == 0 else size) + 12
    return C


def sheet(title, panels, cols, pw, ph, foot=None, title_h=90, foot_h=0):
    rows = math.ceil(len(panels) / cols)
    W = cols * pw + (cols + 1) * 8; H = title_h + rows * ph + (rows + 1) * 8 + foot_h
    S = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(S)
    dr.text((24, 18), title, font=f(40, True), fill=TEXT)
    for i, im in enumerate(panels):
        r, c = divmod(i, cols)
        S.paste(im, (8 + c * (pw + 8), title_h + 8 + r * (ph + 8)))
    if foot:
        y = title_h + rows * (ph + 8) + 22
        for t in foot:
            dr.text((24, y), t, font=f(24), fill=TEXT); y += 36
    return S


def save(im, name):
    im.save(OUT / "images" / name, optimize=True); print("saved", name, im.size)


fmt = lambda q: "J1~J6 " + " · ".join(f"{x:+.1f}" for x in q)

# ---------- (a) pose sheet: side views of the repo postures + rest
NAMES = [("sit", "앉기"), ("lean", "숙이기"), ("recline", "기대기"), ("stand", "서기"), ("head_forward", "고개 내밂"), ("rest", "쉬는 자세")]
pw, ph = 784, 560
panels = []
for key, kor in NAMES:
    v.set("sit" if key == "rest" else key, P[key]["q_deg"])
    tele([0, -0.12, 1.08] if VAR != "previous" else [0, -0.12, 0.98], 1.45 if VAR != "previous" else 1.25, 0, -4, pw, ph)
    im = Image.fromarray(v.render(eye_line() if key != "rest" else []))
    p = P[key]
    lines = [kor]
    if key in ("lean", "head_forward"):
        lines += [(f"눈–화면 {p['eye_screen_distance_m']*1000:.0f} mm (화면이 따라가지 않아 0.50 m보다 가까움)", ORANGE700),
                  f"눈–화면 가운데 높이 차 {p['height_error_mm']:.1f} mm · 화면 기울기 {p['screen_tilt_deg']:+.1f}°"]
    elif key != "rest":
        ok1, ok2 = p["r01_pass"], p["r02_pass"]
        lines += [(f"눈–화면 {p['eye_screen_distance_m']*1000:.0f} mm" + ("" if ok1 else " (0.50~0.70 m 밖)"), TEXT if ok1 else ORANGE700),
                  (f"높이 오차 {p['height_error_mm']:.1f} mm" + (" 합격(±30)" if ok2 else " 불합격(±30), 도달 부족") + f" · 화면 기울기 {p['screen_tilt_deg']:+.1f}°", TEXT if ok2 else ORANGE700)]
    else:
        lines += [f"화면–책상 {p['collision']['min_gap_mm']['monitor-desk']:.0f} mm" + (f" · 화면–받침 패드 {R['rest_contact']['monitor_pad_gap_mm']:.2f} mm(면 접촉)" if "rest_contact" in R else "")]
    col = p["collision"]; hit = col["self_hits"] or col["desk_hits"]
    lines += [fmt(p["q_deg"]) + ("  · 충돌 있음" if hit else "  · 자기·책상 충돌 없음")]
    if key in ("lean", "head_forward"):
        lines[0] += " (경고 자세, 화면은 앉기 자세 유지)"
    panels.append(captioned(im, lines, 150))
foot = ["왼쪽 = 책상 뒤(팔), 오른쪽 = 사용자. 점 = 눈, 선 = 화면 패널 앞면 가운데까지. 눈 위치는 저장소 scenes/desk.xml 키프레임.",
        "자세 선택: R-01(눈–화면 0.50~0.70 m)을 먼저 지키고 R-02 높이 오차(기대기는 32° 시선선)를 최소로, 그중 자기·책상 충돌 없는 후보(0.5° 격자).",
        (f"설치: 걸쇠 안쪽면이 책상 끝에 닿는 경우. 바깥면이면 앉기 {R['reach_table_no_collision_mm']['panel_front/clamp_outer_145']['sit']} mm, 서기 {R['reach_table_no_collision_mm']['panel_front/clamp_outer_145']['stand']} mm."
         if VAR == "previous" else "설치: 걸쇠 세로판 안쪽면이 책상 끝에 닿는 한 가지(바깥면 설치는 지원하지 않음). 책상 두께 30 mm."),
        ("서기는 R-02를 지키지 못한다(도달 부족). " if not P["stand"]["r02_pass"] else f"서기 R-02 합격(높이 오차 {P['stand']['height_error_mm']} mm). ") + "관절각 재생(운동학)이며 강도·처짐은 보지 않는다."]
save(sheet("최종 외형 · MuJoCo 대표 자세", panels, 2, pw, ph + 150, foot, foot_h=4 * 36 + 30), "a_pose_sheet.png")

# per-pose 3/4 views without text
for key, kor in NAMES:
    v.set("sit" if key == "rest" else key, P[key]["q_deg"])
    tele([0.0, -0.05, 1.0], 1.35, 22, -14, 1600, 1200, fovy=30)
    save(Image.fromarray(v.render(eye_line() if key != "rest" else [])), f"pose_{key}_34.png")

# ---------- (b) 5 s move filmstrip rest -> sit
M = R["move_5s"]; Q = np.array(M["q_deg"]); fps = M["fps"]
cuts = [0, 1, 2, 3, 4, 5]; pw, ph = 520, 520
panels = []
for t in cuts:
    q = Q[min(int(round(t * fps)), len(Q) - 1)]
    v.set("sit", q); tele([0, -0.08, 1.0], 1.1, 0, -4, pw, ph)
    im = Image.fromarray(v.render(eye_line()))
    dist = np.linalg.norm(v.site("panel_front") - v.site("user_eye")) * 1000
    panels.append(captioned(im, [f"{t:.0f} s", f"눈–화면 {dist:.0f} mm", "J2 " + f"{q[1]:+.1f} · J3 {q[2]:+.1f} · J4 {q[3]:+.1f}"], 120, 19))
foot = [f"쉬는 자세 → 앉기, 5.0 s 동기 삼각 속도 프로파일. 관절 이동량 J2 {M['delta_deg'][1]:.1f}° · J3 {M['delta_deg'][2]:.1f}° · J4 {M['delta_deg'][3]:.1f}°.",
        f"최고 속도 J2 {M['peak_speed_deg_s'][1]:.1f} / 한도 22 °/s, J3 {M['peak_speed_deg_s'][2]:.1f} / 32, J4 {M['peak_speed_deg_s'][3]:.1f} / 16. 경로 위 자기·책상 충돌 없음.",
        f"참고: 같은 한도에서 앉기 → 기대기 {R['posture_transition_min_time_s']['sit->recline']} s, 앉기 → 서기 {R['posture_transition_min_time_s']['sit->stand']} s가 필요해 5 s 안에 끝나지 않는다(J4 16 °/s가 병목)."]
save(sheet("5초 이동 · 쉬는 자세 → 앉기 (연속 컷 1 s 간격)" + "", panels, 3, pw, ph + 120, foot, foot_h=3 * 36 + 30), "b_move_5s_strip.png")

# ---------- (c) power-loss return
RET_LOOK, RET_AZ, RET_EL = [-0.12, 0.15, 0.95], -40, -28
PL = R["power_loss_return"]; QR = np.array(PL["q_deg"]); TR = np.array(PL["t_s"])
marks = [0.0] + [s["t_start_s"] + s["duration_s"] for s in PL["segments"]]
pw, ph = 520, 460; panels = []
for t in marks:
    i = int(np.argmin(np.abs(TR - t))); q = QR[i]
    v.set("sit", q); tele(RET_LOOK, 1.25, RET_AZ, RET_EL, pw, ph, fovy=28)
    im = Image.fromarray(v.render())
    panels.append(captioned(im, [f"{t:.2f} s", "J1~J6 " + " · ".join(f"{x:+.0f}" for x in q)], 90, 18))
ph += 90
S = sheet("정전 시 쉬는 자세 복귀 · 가장 긴 경로 (10 °/s)" + "", panels, 3, pw, ph, title_h=90, foot_h=560)
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_manager.fontManager.addfont(FONT); plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["axes.unicode_minus"] = False
fig, ax = plt.subplots(figsize=(15.8, 4.2), dpi=100)
cols = ["#111111", "#444444", "#777777"] * 2
styles = ["-", "--", "-.", ":", (0, (6, 2)), (0, (4, 1, 1, 1, 1, 1))]
for j in range(6):
    ax.plot(TR, QR[:, j], color=cols[j], lw=2.2, ls=styles[j], label=f"J{j+1}")
for s in PL["segments"]:
    ax.axvline(s["t_start_s"], color="#DDDDDD", lw=1)
ax.axvline(PL["total_s"], color="#111111", lw=1.5); ax.axvline(PL["deadline_s"], color="#000000", lw=1.5, ls=":")
ax.text(PL["total_s"] - 0.2, 75, f"도착 {PL['total_s']:.2f} s", ha="right", color="#111111", fontsize=12)
ax.text(PL["deadline_s"] - 0.2, 75, f"기한 {PL['deadline_s']:.0f} s", ha="right", color="#000000", fontsize=12)
ax.set_xlim(0, 31); ax.set_ylim(-100, 100); ax.set_xlabel("시간 (s)", color="#111111"); ax.set_ylabel("관절각 (°)", color="#111111")
ax.legend(ncol=6, loc="lower center", frameon=False); ax.grid(alpha=0.25)
for sp in ("top", "right"):
    ax.spines[sp].set_visible(False)
fig.tight_layout(); fig.savefig("tmp_plot.png"); plt.close(fig)
pl = Image.open("tmp_plot.png").convert("RGB"); y0 = 90 + 2 * (ph + 8) + 16
S.paste(pl, (8, y0)); dr = ImageDraw.Draw(S)
segtxt = " → ".join(f"{s['name']} {s['duration_s']:.2f} s" for s in PL["segments"])
yy = y0 + pl.size[1] + 6
for t in [*wrap(dr, segtxt, f(21), S.size[0] - 60),
          f"시작 {tuple(PL['start_deg'])} → 끝 쉬는 자세(J1 유지). 경로 위 자기·책상 충돌 없음, 화면–책상 최소 {PL['min_monitor_desk_gap_mm']:.1f} mm.",
          (f"유효 230경로 {PL['duration_range_s'][0]}~{PL['duration_range_s'][1]} s 모두 충돌 없음. 관절별 가속 한도 안에서 시간 배분. 쉬는 자세에서 화면–받침 패드 {PL['rest_monitor_column_gap_mm']:.2f} mm 면 접촉."
           if "source" in PL else f"구간 시간은 D06-4(G-H1 계산 모델) 값. 각도 배분은 이 재현에서 정함(각도 기준 대응 미확인), 받침 접촉은 형상에 없음.")]:
    for ln in wrap(dr, t, f(21), S.size[0] - 60):
        dr.text((24, yy), ln.replace("\u2212", "-"), font=f(21), fill=TEXT); yy += 32
save(S, "c_power_loss_return.png")

# ---------- (d) top camera
ld = v.m.light_diffuse.copy(); v.m.light_diffuse[:] = ld * 0.55; hl = v.m.vis.headlight.diffuse.copy(); v.m.vis.headlight.diffuse[:] = 0.25
v.set("sit", P["sit"]["q_deg"]); tele([0, -0.15, 0.8], 1.9, 90, -89.5, 1600, 1200, fovy=20)
save(Image.fromarray(v.render(eye_line())), "d_top_view.png")
v.set("sit", P["sit"]["q_deg"]); tele([0, 0.0, 0.8], 1.0, 90, -89.5, 1600, 1200, fovy=20)
save(Image.fromarray(v.render()), "d_top_view_close.png")
v.m.light_diffuse[:] = ld; v.m.vis.headlight.diffuse[:] = hl

# ---------- (e) collision sheet
CS = R["collision_sweep"]
panels = []
pw, ph = 784, 600
qbad = [0, 20, 58.5, 48, 0, 0]
J4FIX = -4.0 if not CS["interlock_rule_check"]["J2=20,J4=-4"]["self_hits"] else float(CS["interlock_scan"]["J2=20"]["max_free_J4_at_J3_58_5_J5_0"])
qfix = [0, 20, 58.5, J4FIX, 0, 0]
for q, col, ttl in ((qbad, (0.85, 0.35, 0.1, 1), "충돌: J2 +20 · J3 +58.5 · J4 +48 · J5 0"), (qfix, None, f"연동 적용: J4를 {J4FIX:+.1f}°로 먼저 내림")):
    v.set("sit", q)
    if col:
        v.highlight(["link1", "monitor"], col)
    tele([0, 0.10, 0.98], 0.75, 0, -4, pw, ph)
    im = Image.fromarray(v.render()); v.reset_colors(); dr = ImageDraw.Draw(im)
    lines = [ttl]
    if col:
        lines += [("긴 팔(Link1)–화면 간섭(주황으로 칠함)", ORANGE700)]
    else:
        g = CS["interlock_rule_check"][f"J2=20,J4={J4FIX:g}" if J4FIX != -4.0 else "J2=20,J4=-4"]["min_gap_mm"]
        lines += [f"간섭 없음. 화면–기둥 {g['monitor-column']:.1f} mm, 화면–받침 {g['monitor-base']:.1f} mm"]
    label(dr, (10, 10), lines, 20)
    panels.append(im)
S = sheet("자기 충돌·책상 충돌 검사 · 72개 한계 조합" + "", panels, 2, pw, ph, title_h=90, foot_h=800)
dr = ImageDraw.Draw(S); x0, y0 = 40, 90 + ph + 40
cw, chh = 74, 46
j56 = [(j5, j6) for j5 in (-93, 0, 93) for j6 in (-92, 0, 92)]
dr.text((x0, y0 - 6), "J2 · J3 · J4", font=f(20, True), fill=TEXT)
for c, (j5, j6) in enumerate(j56):
    dr.text((x0 + 250 + c * cw, y0 - 6), f"J5 {j5:+d}\nJ6 {j6:+d}", font=f(15), fill=TEXT)
rows = [(j2, j3, j4) for j2 in (-35, 20) for j3 in (-164.2, 58.5) for j4 in (-43, 48)]
look = {tuple(r["q_deg"][1:]): r for r in CS["results"]}
for ri, (j2, j3, j4) in enumerate(rows):
    y = y0 + 44 + ri * chh
    dr.text((x0, y + 8), f"{j2:+d} · {j3:+.1f} · {j4:+d}", font=f(19), fill=TEXT)
    for c, (j5, j6) in enumerate(j56):
        r = look[(j2, j3, j4, j5, j6)]
        selfh, deskh = bool(r["self_hits"]), bool(r["desk_hits"])
        fill = (255, 138, 31) if selfh else (LIGHT if not deskh else (255, 255, 255))
        x = x0 + 250 + c * cw
        dr.rectangle([x, y, x + cw - 6, y + chh - 6], fill=fill, outline=TEXT if deskh else (153, 153, 153), width=3 if deskh else 1)
        if deskh:
            dr.text((x + 20, y + 6), "책", font=f(18, True), fill=TEXT)
ix = x0; iy = y0 + 44 + 8 * chh + 60
il = CS["interlock_scan"]
txt = [("결과", True), (f"자기 충돌 {CS['self_collisions']}/72 (주황 칸): 모두 긴 팔–화면, J3 +58.5 · J4 +48 · J5 0", False),
       (f"책상 충돌 {CS['desk_collisions']}/72 (‘책’ 표시): 책상 판 1500 × 700 × 30 mm 가정", False),
       ("연동 조건 확인(J3 +58.5, J5 0, 0.5° 간격)", True),
       (f"J2 +20: J4 ≤ {il['J2=20']['max_free_J4_at_J3_58_5_J5_0']:+.1f}° 간섭 없음", False),
       (f"J2 −35: J4 ≤ {il['J2=-35']['max_free_J4_at_J3_58_5_J5_0']:+.1f}° 간섭 없음", False),
       (f"J4 +48: |J5| ≥ {il['J2=20']['min_abs_J5_free_at_J3_58_5_J4_48']:.0f}° 필요, 또는 J3 ≤ {il['J2=20']['max_free_J3_at_J4_48_J5_0']:+.1f}°", False),
       ("제어 순서: J4 먼저 내림", False), ("→ J5·J6 0 복귀 → 하강", False)]
txt[6:9] = [(txt[6][0] + " · " + txt[7][0] + " " + txt[8][0], False)]
for t, b in txt:
    dr.text((ix, iy), t.replace("\u2212", "-"), font=f(21, b), fill=TEXT); iy += 38
dr.text((x0, y0 + 44 + 8 * chh + 14), "검사: STEP 삼각형 메시(0.1 mm) 정밀 간섭(FCL), 부품 7개 21쌍. 칸 색: 주황 = 자기 충돌, 연회색 = 충돌 없음, 흰 칸 + ‘책’ = 책상만 충돌.", font=f(19), fill=TEXT)
save(S, "e_collision_check.png")

# ---------- videos
def write_video(frames, stem, fps):
    imageio.mimsave(OUT / "video" / f"{stem}.mp4", frames, fps=fps, codec="libx264", quality=8, macro_block_size=8,
                    ffmpeg_params=["-movflags", "+faststart", "-map_metadata", "-1", "-fflags", "+bitexact", "-flags:v", "+bitexact"])
    g = [Image.fromarray(fr).resize((640, 480), Image.LANCZOS).convert("P", palette=Image.ADAPTIVE, colors=200) for fr in frames[::2]]
    g[0].save(OUT / "video" / f"{stem}.gif", save_all=True, append_images=g[1:], duration=int(2000 / fps), loop=0, optimize=True)
    print("video", stem, len(frames))


def bar(img, frac):
    im = Image.fromarray(img); dr = ImageDraw.Draw(im); w, h = im.size
    dr.rectangle([0, h - 10, w, h], fill=LIGHT); dr.rectangle([0, h - 10, int(w * frac), h], fill=TEXT)
    return np.asarray(im)

frames = []
seq = [Q[0]] * 15 + list(Q) + [Q[-1]] * 20
for i, q in enumerate(seq):
    v.set("sit", q); tele([0.0, -0.05, 1.0], 1.35, 22, -14, 1280, 960, fovy=30)
    frames.append(bar(v.render(eye_line()), min(max(i - 15, 0) / (len(Q) - 1), 1)))
write_video(frames, "move_5s_rest_to_sit", 30)
frames = []
idx = list(range(0, len(QR), 3))  # 3x speed: 26.18 s -> 8.7 s
seq = [0] * 5 + idx + [len(QR) - 1] * 10
for k, i in enumerate(seq):
    v.set("sit", QR[i]); tele(RET_LOOK, 1.25, RET_AZ, RET_EL, 1280, 960, fovy=28)
    frames.append(bar(v.render(), TR[i] / PL["deadline_s"]))
write_video(frames, "power_loss_return_x3", 30)
