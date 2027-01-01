"""One result per labelled action, not per frame. Hands-only secondary evaluation."""

import json
from pathlib import Path

import cv2
import mediapipe as mp
from mediapipe.tasks.python import vision

from eye_level_arm.review.vision import Signals, observation

ROOT = Path("results/assets")


def evaluate(model, name, label, frames):
    gated = Signals()
    count = seen = 0
    previous = base = fused = palm = False
    supplemental = []
    for stamp, frame in frames:
        rgb = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
        )
        g = model.recognize(rgb)
        hands = [
            observation(c[0], p) for c, p in zip(g.gestures, g.hand_landmarks) if c
        ]
        start, stop = gated.update(stamp, hands, True)
        raw = any(h.label == "Closed_Fist" for h in hands)
        previous |= any(
            (h.label == "Closed_Fist" and h.score >= 0.45)
            or (h.extended == 0 and h.label in ("Closed_Fist", "None"))
            for h in hands
        )
        count += 1
        seen += int(bool(hands))
        if stop and not raw:
            supplemental.append(round(stamp, 3))
        base |= raw
        fused |= stop
        palm |= start
    if not count:
        raise RuntimeError(name)
    return dict(
        sample=name,
        label=label,
        frames=count,
        detected_hand_frames=seen,
        split="independent"
        if name in ("Fist_picture.jpg", "Typing_hands.jpg")
        else "regression",
        previous_stop=previous if seen else None,
        base_stop=base if seen else None,
        fused_stop=fused if seen else None,
        additional=fused and not base if seen else None,
        missed=label == "fist" and not fused,
        false_stop=label != "fist" and fused if seen else None,
        first_supplemental_s=next(iter(supplemental), None),
        approval=palm,
    )


def typing():
    cap = cv2.VideoCapture(str(ROOT / "typing.webm"), cv2.CAP_FFMPEG)
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        i = due = 0
        while cap.grab():
            t = i / fps
            i += 1
            if t < due:
                continue
            ok, frame = cap.retrieve()
            if not ok:
                raise ValueError("failed to decode")
            yield t, frame
            due += 0.1
    finally:
        cap.release()


def main():
    options = vision.GestureRecognizerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(ROOT / "gesture.task")),
        num_hands=2,
    )
    with vision.GestureRecognizer.create_from_options(options) as model:
        rows = [
            evaluate(model, name, label, [(0.0, cv2.imread(str(ROOT / name)))])
            for name, label in [
                ("closed.jpg", "fist"),
                ("rock.png", "fist"),
                ("cup.jpg", "cup"),
                ("Fist_picture.jpg", "fist"),
                ("Typing_hands.jpg", "typing"),
            ]
        ]
        print(rows, flush=True)
        rows.append(evaluate(model, "typing.webm", "typing", typing()))
    print(rows[-1])
    Path("results/actions.json").write_text(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
