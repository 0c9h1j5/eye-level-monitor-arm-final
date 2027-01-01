"""Development set. Compare framing of public stills without saving face geometry."""

import json

import cv2
import numpy as np
from review_composite import ASSETS

from eye_level_arm.review.vision import video


def main():
    path = ASSETS / "framing.avi"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10, (512, 512))
    labels = []
    try:
        for name in ("portrait.png", "palm.png", "fist.jpg"):
            src = cv2.imread(str(ASSETS / name))
            for size in (512, 384, 256):
                for flip in (0, 1):
                    tile = np.full((512, 512, 3), 188, np.uint8)
                    ratio = size / max(src.shape[:2])
                    view = cv2.resize(src, None, fx=ratio, fy=ratio, interpolation=cv2.INTER_AREA)
                    h, w = view.shape[:2]
                    x, y = (512 - w) // 2, (512 - h) // 2
                    tile[y : y + h, x : x + w] = view if flip == 0 else cv2.flip(view, 1)
                    labels.append([name, size, flip])
                    writer.write(tile)
    finally:
        writer.release()
    rows = []
    for label, (_, ft, _) in zip(labels, video(path)):
        rows.append(
            [
                label,
                [(h.label, round(h.score, 3), h.extended) for h in ft.hands],
                ft.uv is not None,
                round(float(ft.pitch), 3),
            ]
        )
    print(rows)
    (ASSETS.parent / "framing.json").write_text(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
