"""Instrument unchanged file inference. No image, mesh, or original audio exported."""

import hashlib
import json
import sys
import urllib.request
import zipfile
from collections import Counter
from pathlib import Path

import numpy as np
from review_assets import EXPECTED

from eye_level_arm.review import vision as v

root = Path("results/d22")
assets = Path("results/assets")
names = {
    "squat": "Squat_and_Frontal_Raise.webm",
    "abc": "Alphabets_-_Ghanaian_Sign_Language.webm",
    "coffee": "A_cup_of_Kenyan_Coffee.webm",
}


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def get(name):
    if name == "cafe":
        p = assets / "cafe.mp4"
        if not p.exists():
            with urllib.request.urlopen(
                "https://assets.mixkit.co/videos/223/223-720.mp4", timeout=45
            ) as r:
                b = r.read(25000001)
                assert len(b) < 25000001 and b[4:8] == b"ftyp"
                p.write_bytes(b)
        return p
    p = assets / (name + ".webm")
    if not p.exists():
        title = names[name]
        h = hashlib.md5(title.encode()).hexdigest()
        url = f"https://upload.wikimedia.org/wikipedia/commons/{h[0]}/{h[:2]}/{title}"
        print(url, flush=True)
        with urllib.request.urlopen(
            urllib.request.Request(
                url,
                headers={"User-Agent": "EyeLevelReview/1.1 (academic offline study)"},
            ),
            timeout=40,
        ) as r:
            b = r.read(25000001)
            assert len(b) < 25000001 and b.startswith(b"\x1aE")
            p.write_bytes(b)
    if p.name in EXPECTED:
        assert sha(p) == EXPECTED[p.name]
    return p


class Spy:
    def __init__(self, m):
        self.m = m

    def detect(self, image):
        self.image = image
        self.result = self.m.detect(image)
        return self.result


def audit(name):
    p = get(name)
    baseline = Path("logs/v110/rgb", name + ".json")
    if baseline.exists() and json.loads(baseline.read_text())["sha256"] != sha(p):
        raise ValueError("different recording")
    rows = []
    original = v.features

    def probe(frame, models):
        g, f, b = models
        f, b = Spy(f), Spy(b)
        ft = original(frame, (g, f, b))
        assert f.image is b.image and np.array_equal(
            frame[:, :, ::-1], f.image.numpy_view()
        )
        face = f.result.face_landmarks
        pose = b.result.pose_landmarks

        def inside(x):
            return 0 <= x.x < 1 and 0 <= x.y < 1

        left, right = [
            int(len(pose) == 1 and pose[0][i].visibility >= 0.6) for i in (11, 12)
        ]
        both = left and right
        iris = int(len(face) == 1 and all(inside(face[0][i]) for i in (468, 473)))
        valid = ft.uv is not None
        assert valid == (len(face) == 1 and both)

        row = dict(
            face=len(face),
            pose=len(pose),
            iris=iris,
            L=left,
            R=right,
            both=both,
            joint=int(valid),
            out=int(len(pose) == 1 and not all(inside(pose[0][i]) for i in (11, 12))),
            blink=int(ft.blink),
            hands=[[h.label, round(h.score, 6), h.extended, h.tight] for h in ft.hands],
        )
        if both and len(pose) == 1:
            row["shoulder_y"] = round((pose[0][11].y + pose[0][12].y) / 2, 3)
        rows.append(row)
        return ft

    v.features = probe
    signals = v.Signals()
    last = -1
    located = 0
    try:
        for t, ft, shape in v.video(p):
            assert t > last
            last = t
            located += int(v.locate(t, ft, None, v.BASE) is not None)
            palm, stop = signals.update(t, ft.hands, True)
            rows[-1].update(t=t, palm=int(palm), stop=int(stop))
    finally:
        v.features = original
    counts = {
        k: sum(x[k] for x in rows)
        for k in ["iris", "L", "R", "both", "joint", "out", "blink", "palm", "stop"]
    }
    counts["face_pose_hist"] = dict(
        Counter(str(x["face"]) + "," + str(x["pose"]) for x in rows)
    )
    counts.update(
        frames=len(rows),
        face1=sum(x["face"] == 1 for x in rows),
        pose1=sum(x["pose"] == 1 for x in rows),
        rgb_metric_target=located,
    )
    counts["hands"] = dict(Counter(h[0] for x in rows for h in x["hands"]))
    if name in ("game", "news"):
        old = json.loads(Path("logs/v110", name + ".json").read_text())["counts"]
        assert all(
            old[a] == counts[b]
            for a, b in [
                ("frames", "frames"),
                ("face_pose", "joint"),
                ("blink", "blink"),
                ("filtered_palm", "palm"),
                ("stop_frames", "stop"),
            ]
        )
    print(name, counts, flush=True)
    (root / (name + ".json")).write_text(
        json.dumps(dict(sha256=sha(p), shape=shape, counts=counts, rows=rows))
    )


if __name__ == "__main__":
    root.mkdir(exist_ok=True, parents=True)
    failures = []
    for n in sys.argv[1:]:
        try:
            audit(n)
        except Exception:
            import traceback

            traceback.print_exc()
            failures.append(n)
    if failures:
        raise SystemExit(f"failed: {failures}")
    with zipfile.ZipFile(root / "out.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for p in root.glob("*.json"):
            z.write(p, p.name)
