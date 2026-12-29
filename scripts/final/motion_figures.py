"""최종 장면용 이동 그림과 영상. 저장소에서 PYTHONPATH=src python scripts/final/motion_figures.py (macOS, Pillow, ffmpeg)."""

import itertools
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
from mjview import View
from PIL import Image, ImageDraw, ImageFont

from eye_level_arm.control.motion import (
    return_points,
    trapezoid_duration,
    trapezoid_state,
)
from eye_level_arm.run import CFG, REST, descent_segment_ok

out = Path("assets")
out.mkdir(exist_ok=True)


def font(n):
    return ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", n, index=6)


v = View(Path(__file__).resolve().parents[2] / "scenes/desk_final.xml", 960, 600)
v.opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
v.opt.sitegroup[:] = 0
v.m.vis.quality.shadowsize = 2048
v.m.vis.quality.offsamples = 4
v.resize(960, 600)


def shot(q, key="sit", view=([0, -0.04, 1.08], 4.85, -29, -14)):
    v.set(key, q)
    v.look(*view, fovy=12)
    return Image.fromarray(v.render())


poses = CFG["pose_deg"]
for desc in (False, True):
    name, strip, title = (
        (
            "power_loss_return_x3",
            "c_power_loss_return",
            "서기에서 쉬기까지   /   정전 복귀 예시   3배속",
        )
        if desc
        else (
            "move_5s_rest_to_sit",
            "b_move_5s_strip",
            "쉬기에서 앉기까지   /   5초 이동",
        )
    )
    a = np.radians(poses["scene_stand"]) if desc else REST
    seq = np.array(
        [a, *return_points(a, REST, descent_segment_ok, None, None)]
        if desc
        else [a, np.radians(poses["sit"])]
    )
    dt = [trapezoid_duration(x, y, descent=desc) for x, y in itertools.pairwise(seq)]
    T = sum(dt) + (CFG["power"]["pad_hold_s"] if desc else 0)
    print(name, T, np.degrees(seq), dt, flush=True)
    assert abs(T - (23.37011 if desc else 5)) < 1e-5

    def frame(t, seq=seq, dt=dt, desc=desc):
        u = t
        q = seq[-1]
        for x, y, d in zip(seq, seq[1:], dt):
            if u < d:
                q = x + (y - x) * trapezoid_state(x, y, u, descent=desc)[0]
                break
            u -= d
        q = np.degrees(q)
        im = Image.new("RGB", (960, 682), "white")
        im.paste(
            shot(q, "stand", ([0, -0.18, 1.25], 6.85, -29, -12)) if desc else shot(q)
        )
        dr = ImageDraw.Draw(im)
        dr.text(
            (25, 614),
            f"{t:.2f}초      J2  {q[1]:+.1f}°        J3  {q[2]:+.1f}°        J4  {q[3]:+.1f}°".replace(
                "+0.0", "0.0"
            ),
            font=font(35),
            fill="#002b3b",
        )
        return im

    sheet = Image.new("RGB", (1920, 1040), "white")
    dr = ImageDraw.Draw(sheet)
    dr.text((18, 12), title.replace("   3배속", ""), font=font(42), fill="#002b3b")
    for i, t in enumerate([0, 5, 10, 15, 20, T] if desc else range(6)):
        sheet.paste(
            frame(t).resize((636, 452), Image.Resampling.LANCZOS),
            ((i % 3) * 642, 76 + i // 3 * 456),
        )
    dr.text(
        (18, 990),
        "13일차 모의 경로    "
        + (
            "마지막 1초는 받침에서 유지합니다. 전원 차단까지의 전체 시간은 별도입니다."
            if desc
            else "관절 이동량은 J2 55°, J3 9.6°, J4 8°입니다. J2 최고 속도는 초당 22°입니다."
        ),
        font=font(29),
        fill="#002b3b",
    )
    sheet.save(out / (strip + ".png"))
    if "test" in sys.argv:
        continue
    fps = 24
    process = subprocess.Popen(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "960x744",
            "-r",
            str(fps),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "16",
            "-movflags",
            "+faststart",
            str(out / (name + ".mp4")),
        ],
        stdin=subprocess.PIPE,
    )
    for t in np.linspace(0, T, round(T * fps / (3 if desc else 1))):
        im = Image.new("RGB", (960, 744), "#002b3b")
        im.paste(frame(t), (0, 62))
        ImageDraw.Draw(im).text((20, 8), title, font=font(32), fill="white")
        process.stdin.write(im.tobytes())
    process.stdin.close()
    assert process.wait() == 0
    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-i",
            str(out / (name + ".mp4")),
            "-vf",
            "fps=12,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse=dither=bayer",
            "-loop",
            "0",
            str(out / (name + ".gif")),
        ],
        check=True,
    )
for key in ["sit", "recline", "stand"]:
    shot(
        poses["scene_stand" if key == "stand" else key],
        key,
        ([0, -0.16, 1.21], 6.55, -26, -17),
    ).save(out / f"scene_final_{key}_arm.png")
shot(poses["sit"], "sit", ([0, -0.19, 0.75], 7.45, 90, -90)).save(
    out / "d_top_view.png"
)
v.r.close()
