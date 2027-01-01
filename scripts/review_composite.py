"""Generated clip made from three public stills. Synthesized depths, no measured scale."""

import json
from pathlib import Path

import cv2
import numpy as np
from review_replay import synchronized

from eye_level_arm.review.depth import render
from eye_level_arm.review.vision import video

ASSETS = Path("results/assets")


def generate(initial):
    portrait = cv2.imread(str(ASSETS / "portrait.png"))
    palm = cv2.imread(str(ASSETS / "palm.png"))
    fist = cv2.imread(str(ASSETS / "fist.jpg"))
    path = ASSETS / ("initial.avi" if initial else "composite.avi")
    writer = cv2.VideoWriter(
        str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10, (640, 360) if initial else (1024, 512)
    )
    if not writer.isOpened():
        raise RuntimeError("MJPG writer unavailable")
    try:
        for i in range(23):
            if not initial:
                tiles = np.full((512, 1024, 3), 188, np.uint8)
                tiles[64:448, 64:448] = cv2.resize(portrait, (384, 384), interpolation=cv2.INTER_AREA)
                if i >= 4:
                    src = cv2.flip(palm, 1) if i < 15 else fist
                    scale = 256 / max(src.shape[:2])
                    img = cv2.resize(src, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                    h, w = img.shape[:2]
                    y, x = (512 - h) // 2, 512 + (512 - w) // 2
                    tiles[y : y + h, x : x + w] = img
                writer.write(tiles)
                continue
            frame = np.full((360, 640, 3), 190, np.uint8)
            frame[90:290, 232:432] = cv2.resize(portrait, (200, 200), interpolation=cv2.INTER_AREA)
            if 4 <= i < 15:
                frame[58:302, 40:195] = cv2.resize(palm, (155, 244), interpolation=cv2.INTER_AREA)
            elif i >= 15:
                frame[109:251, 4:217] = cv2.resize(fist, (213, 142), interpolation=cv2.INTER_AREA)
            writer.write(frame)
    finally:
        writer.release()
    return path


def main():
    import sys

    initial = "--initial" in sys.argv
    clip = generate(initial)
    desk = render([])
    sidecar = ASSETS / clip.stem
    sidecar.mkdir(exist_ok=True)
    records = list(video(clip, tiled=not initial))
    details = []
    for i, (stamp, f, shape) in enumerate(records):
        details.append(
            [stamp, [(h.label, round(h.score, 3), h.extended) for h in f.hands], f.uv is not None]
        )
        np.savez_compressed(
            sidecar / f"{i:06d}.npz",
            depth=np.full(shape, 0.78, dtype=np.float32),
            desk=desk,
            rgb_t=stamp,
            depth_t=stamp,
            map_t=stamp,
            receipt=stamp + 0.04,
            button=False,
            follow_off=False,
        )
    result = dict(detections=details, loop=synchronized(records, sidecar))
    replay = result["loop"]
    if replay["stopped"] is not None:
        centers = [x["center_mm"] for x in replay["motion"] if 1.5 <= x["t"] <= replay["stopped"]]
        result["extra_mm_10ms"] = float(np.linalg.norm(np.diff(centers, axis=0), axis=1).sum())
    print(details[::5], replay["events"][:5], replay["stopped"])
    Path("results", clip.stem + ".json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
