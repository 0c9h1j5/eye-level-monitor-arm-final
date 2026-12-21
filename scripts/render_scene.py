"""장면 v0 그림 만들기: keyframe 5개를 사람 옆에서 비스듬히 본 고정 카메라로, 앉기 자세는 cam_base·cam_monitor로도 그린다.

사용: uv run python scripts/render_scene.py [scenes/desk.xml]
결과: docs/img/generated/render_scene/scene_v0_<keyframe 이름>.png 5장, docs/img/generated/render_scene/scene_v0_cam_base.png·scene_v0_cam_monitor.png 각 1장,
      docs/img/generated/render_scene/scene_v0_<keyframe 이름>_arm.png 5장(모니터암이 보이는 카메라 view_arm)
"""
import struct
import sys
import zlib
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
path = sys.argv[1] if len(sys.argv) > 1 else str(ROOT / "scenes/desk.xml")
OUT = ROOT / "docs/img/generated/render_scene"
W, H = 960, 720


def write_png(file, rgb):
    """RGB 배열(H, W, 3, uint8)을 PNG로 저장한다(외부 패키지 없이)."""
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 9))
           + chunk(b"IEND", b""))
    Path(file).write_bytes(png)


m = mujoco.MjModel.from_xml_path(path)
d = mujoco.MjData(m)
OUT.mkdir(parents=True, exist_ok=True)

# 고정 카메라: 사용자 오른쪽(+x)·뒤쪽에서 비스듬히, 위에서 조금 내려다봄
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = [0.0, -0.20, 1.00]
cam.distance = 3.0
cam.azimuth = 145.0
cam.elevation = -18.0

opt = mujoco.MjvOption()
with mujoco.Renderer(m, H, W) as r:
    for i in range(m.nkey):
        name = m.key(i).name
        mujoco.mj_resetDataKeyframe(m, d, i)
        mujoco.mj_forward(m, d)
        r.update_scene(d, camera=cam, scene_option=opt)
        write_png(OUT / f"scene_v0_{name}.png", r.render())
        print("저장:", OUT / f"scene_v0_{name}.png")
        # 모니터암이 보이는 각도(책상 뒤쪽 위)
        r.update_scene(d, camera="view_arm", scene_option=opt)
        write_png(OUT / f"scene_v0_{name}_arm.png", r.render())
        print("저장:", OUT / f"scene_v0_{name}_arm.png")
        if i == 0:  # 앉기 자세의 카메라 2대 그림(외형 4차 장면). 화면 비율은 사양대로: cam_base 수평 110°(1280×720), cam_monitor 78°×50°(1280×737)
            for cam_name, (cw, ch) in {"cam_base": (1280, 720), "cam_monitor": (1280, 737)}.items():
                with mujoco.Renderer(m, ch, cw) as rc:
                    rc.update_scene(d, camera=cam_name, scene_option=opt)
                    write_png(OUT / f"scene_v0_{cam_name}.png", rc.render())
                print("저장:", OUT / f"scene_v0_{cam_name}.png")
