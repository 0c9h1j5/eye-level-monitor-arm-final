"""Fixed right-hand region on development clip. Second scene uses identical transform."""

import json

import cv2
import mediapipe as mp
from mediapipe.tasks.python import vision
from review_rgb import assets, get, root, v
from review_rgb_path import path


def run(native=False):
    cap = cv2.VideoCapture(str(get("game")), cv2.CAP_FFMPEG)
    fps = cap.get(5)
    opt = vision.GestureRecognizerOptions(
        base_options=mp.tasks.BaseOptions(
            model_asset_path=str(assets / "gesture.task")
        ),
        num_hands=2,
    )
    with vision.GestureRecognizer.create_from_options(opt) as model:
        due = i = 0
        signals = v.Signals()
        frames = []
        rows = []
        while cap.grab():
            t = i / fps
            i += 1
            if not native and t + 1e-9 < due:
                continue
            due += 0.1
            if t < 9:
                continue
            if t >= 40:
                break
            ok, x = cap.retrieve()
            assert ok
            h, w = x.shape[:2]
            x = x[int(h * 0.30) : int(h * 0.73), int(w * 0.65) :]
            x = cv2.rotate(x, cv2.ROTATE_90_CLOCKWISE)
            rgb = cv2.cvtColor(cv2.resize(x, None, fx=2, fy=2), cv2.COLOR_BGR2RGB)
            r = model.recognize(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))
            hands = [
                v.observation(c[0], p)
                for c, p in zip(r.gestures, r.hand_landmarks)
                if c
            ]
            palm, stop = signals.update(t, hands, True)
            rows.append(dict(t=t, hands=[vars(x) for x in hands], palm=palm, stop=stop))
            frames.append((t, hands))
    cap.release()
    result = dict(rows=rows, fps=fps)
    if native:
        # Explicit fixture lead-in, never counted as recorded frames.
        from review_trials import PALM

        for key, a, b in [
            ("palm", 10.8, 20.4),
            ("moving", 17.1, 20.4),
            ("second_palm", 26.6, 32.4),
        ]:
            pre = [
                (k / 10, [PALM] if key == "moving" and 4 <= k < 11 else [])
                for k in range(12)
            ]
            result[key] = path(
                pre + [(t - a + 1.2, h) for t, h in frames if a <= t < b]
            )
        (root / "native.json").write_text(json.dumps(result, default=float))
        return
    for key, start, end in [("first", 9, 21), ("second", 21, 40)]:
        stream = [(t - start, h) for t, h in frames if start <= t < end]
        result[key] = path(stream)
    (root / "hand.json").write_text(json.dumps(result, default=float))


if __name__ == "__main__":
    import sys

    run("--native" in sys.argv)
