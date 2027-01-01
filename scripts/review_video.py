"""Frame counts for unlabelled public clips. Do not store face images or landmarks."""

import json
from collections import Counter
from pathlib import Path

from eye_level_arm.review.vision import Signals, video


def measure(path):
    signals = Signals()
    counts = Counter()
    events = []
    state = None
    raw_palm = raw_fist = False
    for t, obs, _ in video(path):
        counts["frames"] += 1
        counts["face_pose"] += int(obs.uv is not None)
        counts["blink"] += int(obs.blink)
        counts["two"] += int(len(obs.hands) > 1)
        for h in obs.hands:
            counts[h.label] += 1
        has_palm = any(h.label == "Open_Palm" for h in obs.hands)
        has_fist = any(h.label == "Closed_Fist" for h in obs.hands)
        counts["raw_palm_edges"] += int(has_palm and not raw_palm)
        counts["raw_fist_edges"] += int(has_fist and not raw_fist)
        raw_palm, raw_fist = has_palm, has_fist
        palm, fist = signals.update(t, obs.hands, True)
        counts["filtered_palm"] += int(palm)
        counts["stop_frames"] += int(fist)
        counts["stop_edges"] += int(fist and not state)
        if palm or fist and not state:
            events.append((round(t, 3), "palm" if palm else "stop"))
        state = fist
    return dict(counts=counts, events=events)


if __name__ == "__main__":
    for name in ("game", "news"):
        result = measure(Path("results/assets") / (name + ".webm"))
        Path("results", name + ".json").write_text(json.dumps(result))
        print(name, result["counts"], flush=True)
