"""Windows only. Exercise the public file CLI with synthetic depth and public stills."""

import json
from pathlib import Path
import subprocess
import sys
import cv2
import numpy as np

from eye_level_arm.review.depth import render
from review_composite import ASSETS


def generate(case, root):
    folder = root / case
    folder.mkdir(parents=True, exist_ok=False)
    movie = folder.with_suffix(".avi")
    photo = cv2.imread(str(ASSETS / "portrait.png"))
    palm = cv2.flip(cv2.imread(str(ASSETS / "palm.png")), 1)
    scale = 256 / max(palm.shape[:2])
    palm = cv2.resize(palm, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    h, w = palm.shape[:2]
    x, y = 512 + (512 - w) // 2, (512 - h) // 2
    desk = render([])
    writer = cv2.VideoWriter(
        str(movie), cv2.VideoWriter_fourcc(*"MJPG"), 10, (1024, 512)
    )
    if not writer.isOpened():
        raise OSError(movie)
    try:
        for i in range(
            {
                "head": 120,
                "shoulder": 50,
                "approach": 36,
                "rise": 132,
                "alert": 32,
                "combined": 100,
                "tail": 70,
                "lean_tail": 77,
            }[case]
        ):
            tiles = np.full((512, 1024, 3), 188, np.uint8)
            standing = (case in ("rise", "combined") and (i == 0 or i >= 70)) or (
                case == "alert" and i == 0
            )
            top = 0 if standing else 64
            tiles[top : top + 384, 64:448] = cv2.resize(
                photo, (384, 384), interpolation=cv2.INTER_AREA
            )
            start = 73 if case == "head" else 4
            if start <= i < start + 10:
                tiles[y : y + h, x : x + w] = palm
            writer.write(tiles)
            depth = np.full((360, 640), 0.83 if standing else 0.78, dtype=np.float32)
            if case == "head" and i >= 3:
                depth[:145] = 0.71
            if case == "shoulder" and i >= 3:
                depth[145:] = 0.68
            if case in ("lean_tail", "tail"):
                depth[:] = 0.72
            if case == "lean_tail":
                depth[145:] = 0.72 - min(i, 31) * 0.0028
            if (case == "approach" and i >= 19) or (case == "tail" and i >= 60):
                depth[:] = 0.69 if case == "tail" else 0.75
            t = i / 10
            np.savez_compressed(
                folder / f"{i:06d}.npz",
                depth=depth,
                desk=desk,
                rgb_t=t,
                depth_t=t,
                map_t=t,
                receipt=t + 0.04,
                button=False,
                follow_off=False,
            )
    finally:
        writer.release()
    args = [
        sys.executable,
        "scripts/review_replay.py",
        str(movie),
        str(folder),
        "--tiled",
    ]
    if case in ("rise", "alert", "combined"):
        args.extend(["--standing-frame", "0"])
    if case in ("alert", "combined"):
        alerts = folder / "alerts"
        alerts.mkdir()
        np.savez_compressed(
            alerts / "000.npz",
            stamp=7.86 if case == "combined" else 1.46,
            receipt=7.88 if case == "combined" else 1.48,
            desk=render([("box", [0, -0.19, 0.22], [0.07, 0.07, 0.215])]),
        )
        args.extend(["--alerts", str(alerts)])
    with (root / (case + ".json")).open("xb") as out:
        subprocess.run(args, stdout=out, check=True)
    result = json.loads((root / (case + ".json")).read_text())
    print(case, result["events"], result["plans"], result["brakes"], flush=True)


if __name__ == "__main__":
    for case in sys.argv[2:] or [
        "alert",
        "combined",
        "rise",
        "head",
        "shoulder",
        "approach",
        "tail",
        "lean_tail",
    ]:
        generate(case, Path(sys.argv[1]))
