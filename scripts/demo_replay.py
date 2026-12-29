"""11일차. seed 0 실측 추적표·상태표를 대조하고 desk_final 장면에 재생한다."""
import argparse
import csv
from pathlib import Path

import imageio_ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from eye_level_arm.io.sim import ArmSim

ROOT = Path(__file__).resolve().parents[1]
COLORS = {"S1": "#50778b", "S2": "#986633", "S3": "#087568", "S6": "#633c8a", "S9": "#c83c30"}


def table(path):
    with path.open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def chart(rows, states, path):
    image = Image.new("RGB", (1440, 490), "#f8fafc")
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=21)
    def label(x, y, text):
        draw.text((x, y), text, fill="#172e44", font=font)
    def x(t):
        return 80 + 11 * float(t)
    def y(d):
        return 409 - float(d) * 245
    label(30, 18, "SEED 0    /    Eye to screen (m)     |     target 0.50 to 0.70 m")
    draw.rectangle((80, y(.7), 1400, y(.5)), "#c7eddf")
    for v in (.2, .5, .7, 1, 1.3):
        draw.line((80, y(v), 1400, y(v)), "#cad5df")
        label(24, y(v)-12, str(v))
    for i in range(0, 121, 10):
        draw.line((x(i), 72, x(i), 423), "#dfe5eb")
        label(x(i)-10, 432, f"{i}s")
    draw.line([(x(r["t"]), y(r["dist_m"])) for r in rows], "#112d52", width=3)
    for i, state in enumerate(COLORS):
        draw.rectangle((670+145*i, 24, 700+145*i, 42), COLORS[state])
        label(710+145*i, 20, state)
    for a, b in zip(states, states[1:]+[dict(t_s=120)]):
        draw.rectangle((x(a["t_s"]), 380, x(b["t_s"]), 418), COLORS[a["state"]])
    image.save(path)


def replay(folder, video=False):
    rows, states = table(folder/"trace.csv"), table(folder/"run_0.csv")
    model = mj.MjModel.from_xml_path(str(ROOT/"scenes/desk_final.xml"))
    data = mj.MjData(model)
    sim = ArmSim(np.zeros(6))
    mj.mj_resetDataKeyframe(model, data, model.key("sit").id)
    previous = current = "sit"
    peak = distance_error = index = 0
    if video:
        options = mj.MjvOption()
        options.flags[mj.mjtVisFlag.mjVIS_RANGEFINDER] = False
        options.sitegroup[:] = 0
        camera = mj.MjvCamera()
        mj.mjv_defaultCamera(camera)
        camera.lookat[:] = (0, -.28, .97)
        camera.azimuth, camera.elevation, camera.distance = 165, -12, 2.32
        model.vis.quality.shadowsize = 1024
        renderer = mj.Renderer(model, height=540, width=960)
        stream = imageio_ffmpeg.write_frames(str(folder/"demo_0.mp4"), (960, 540), fps=10,
                                             macro_block_size=1, codec="libx264", quality=8)
        stream.send(None)
        font = ImageFont.load_default(size=23)
    assert len(rows) == 1201 and states[0]["t_s"] == "0.0"
    for i, row in enumerate(rows):
        t = float(row["t"])
        assert t == i/10
        while index+1 < len(states) and float(states[index+1]["t_s"]) <= t:
            index += 1
        assert states[index]["state"] == row["state"]
        if current != row["posture"]:
            previous, current = current, row["posture"]
        a, b = model.key(previous), model.key(current)
        u = float(row["fraction"])
        data.mocap_pos[:] = ((1-u)*a.mpos + u*b.mpos).reshape(-1, 3)
        quats = ((1-u)*a.mquat + u*b.mquat).reshape(-1, 4)
        data.mocap_quat[:] = quats / np.linalg.norm(quats, axis=1)[:, None]
        q = np.radians([float(row[f"q{j}_deg"]) for j in range(1, 7)])
        data.qpos[:6] = sim.data.qpos[:] = q
        mj.mj_forward(sim.model, sim.data)
        mj.mj_forward(model, data)
        base = data.body("arm_base").xpos
        for part, site, prefix in (("person_user_head", "user_eye", "eye"),
                                   ("person_user", "user_shoulder_l", "shoulder")):
            target = base[1:] + [float(row[prefix+"_y"]), float(row[prefix+"_z"])]
            data.mocap_pos[model.body(part).mocapid[0], 1:] += target - data.site(site).xpos[1:]
        mj.mj_forward(model, data)
        peak = max(peak, np.linalg.norm(data.xanchor[:6]-base-sim.data.xanchor, axis=1).max())
        d = np.linalg.norm(data.site("user_eye").xpos - data.site("panel_front").xpos)
        distance_error = max(distance_error, abs(d - float(row["dist_m"])))
        if video:
            renderer.update_scene(data, camera=camera, scene_option=options)
            image = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(image)
            draw.rectangle((18, 18, 415, 62), "#142c41")
            draw.text((31, 26), f"SEED 0   /   {t:05.1f} s   /   {row['state']}   /   {d:.3f} m",
                      font=font, fill="white")
            if i in (100, 200, 320):
                image.save(folder/f"frame_{i}.png")
            stream.send(image.tobytes())
    if video:
        stream.close()
        renderer.close()
    print(f"{len(rows)} frames, {len(states)} states, max joint delta {peak*1000:.8f} mm, "
          f"max distance delta {distance_error*1000:.6f} mm")
    assert peak < 1e-6 and distance_error <= .000051
    chart(rows, states, folder/"timeline_0.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--video", action="store_true")
    options = parser.parse_args()
    replay(options.folder, options.video)
