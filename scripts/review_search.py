"""Single frozen offline experiment. No file metadata in Search. Windows project venv only."""

import hashlib, json, sys, time, platform
from importlib import metadata
from pathlib import Path
from dataclasses import replace
import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import vision
from review_trials import DEPTH, PALM, FIST, fixture
from eye_level_arm.review.vision import Signals, observation
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.review.depth import estimate, render
from eye_level_arm.run import DT

assets = Path("results/assets")
out = Path("results/d23")
windows = {
    "game.webm": dict(
        palm=(10.8, 14.8),
        lower=(14.54, 15.12),
        fist=(17.1, 20.4),
        palm2=(26.65, 27.8),
        miss=(30.9, 31.9),
        transition=(30.44, 32.1),
        holdout=(34, 34.8),
    ),
    "cafe.mp4": dict(cup=(4.6, 7.3)),
    "abc.webm": dict(signA=(7.8, 8.5), signB=(9.4, 9.9), signS=(37.9, 38.5)),
    "typing.webm": dict(typing=(0, 10000)),
}


def save(name, obj):
    with (out / (name + ".json")).open("x", encoding="utf8") as f:
        json.dump(obj, f, default=float)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def detect(model, x):
    r = model.recognize(
        mp.Image(
            image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(x, cv2.COLOR_BGR2RGB)
        )
    )
    for c, p in zip(r.gestures, r.hand_landmarks):
        if c:
            yield (
                observation(c[0], p),
                np.array([(a.x, a.y) for a in p]) * [x.shape[1], x.shape[0]],
            )


def guard(h, p):
    # Strong model stops unchanged. Auxiliary only with curled fingers and thumb across palm.
    if (
        h.label == "None"
        and h.extended == 0
        and not (
            h.tight
            and np.linalg.norm(p[4] - p[13]) < np.linalg.norm(p[5] - p[17]) * 0.75
        )
    ):
        return replace(h, label="uncertain")
    return h


def combine(primary, crops):
    # A crop may veto, never grant. No identity assumptions or merging.
    return [guard(h, p) for h, p in primary] + [
        replace(h, label="proposal") if h.label == "Open_Palm" else h
        for h in (guard(h, p) for h, p in crops)
    ]


class Search:
    def __init__(self, mode, model):
        self.mode, self.model = mode, model
        self.last = []
        self.missing = 0

    def run(self, x):
        h, w = x.shape[:2]
        if self.mode == "fixed":
            x = cv2.resize(
                cv2.rotate(
                    x[int(h * 0.30) : int(h * 0.73), int(w * 0.65) :],
                    cv2.ROTATE_90_CLOCKWISE,
                ),
                None,
                fx=2,
                fy=2,
            )
        primary = list(detect(self.model, x))
        if self.mode != "auto":
            return [a for a, p in primary], 1, len(primary)
        self.missing = 0 if primary else self.missing + 1
        boxes = []
        for a, p in primary:
            center = (p.min(0) + p.max(0)) / 2
            size = max(0.28 * min(w, h), 2 * np.ptp(p, axis=0).max())
            boxes.append((*center, size))
        candidates = []
        if not primary or any(a.label == "None" for a, p in primary):
            candidates = boxes or (self.last if self.missing <= 2 else [])
            if not candidates:
                candidates = [
                    (w * i, h * j, 0.68 * max(w, h))
                    for i in (0.25, 0.75)
                    for j in (0.25, 0.75)
                ]
        if boxes:
            self.last = boxes
        extra = []
        for u, v, d in candidates:
            patch = x[
                max(0, int(v - d / 2)) : int(v + d / 2),
                max(0, int(u - d / 2)) : int(u + d / 2),
            ]
            if patch.size:
                patch = cv2.rotate(patch, cv2.ROTATE_90_CLOCKWISE)
                extra.extend(detect(self.model, cv2.resize(patch, None, fx=2, fy=2)))
        return combine(primary, extra), 1 + len(candidates), len(primary)


def gate(seq):
    s = Signals()
    for i in range(12):
        s.update(i / 10, [], True)
    return [s.update(1.2 + t - seq[0][0], hands, True) for t, hands in seq]


def motion(seq, armed, key=False):
    loop = Replay()
    frames = [(k / 10, [PALM] if armed and 4 <= k < 11 else []) for k in range(12)]
    frames.extend((1.2 + t - seq[0][0], hands) for t, hands in seq)
    end = frames[-1][0]
    frames.extend((end + i / 10, []) for i in range(1, 9))
    track = []
    i = 0
    for k in range(int((end + 0.8) / DT)):
        t = k * DT
        f = None
        if i < len(frames) and t + 1e-9 >= frames[i][0] + 0.04:
            stamp, hands = frames[i]
            i += 1
            f = Frame(stamp, fixture(hands), DEPTH, table, stamp, stamp)
        track.append([t, max(abs(np.degrees(loop.sim.qd))), *loop.sim.screen()[0]])
        loop.tick(t, f, button=key and k == 620)
    a = np.array(track)
    info = dict(
        events=loop.events,
        move=any(e[2] == "move" and e[0] >= 1.2 for e in loop.events),
    )
    e = next((e for e in loop.events if e[1] == "S9"), None)
    if e:
        j = round(e[0] / DT)
        info.update(request=e[0], speed=a[j, 1], signal=e[5])
        stops = np.where((a[:, 0] >= e[0]) & (a[:, 1] < 0.5))[0]
        if a[j, 1] >= 0.5 and len(stops):
            z = int(stops[0])

            def dist(b):
                return (
                    np.linalg.norm(np.diff(a[b : z + 1, 2:], axis=0), axis=1).sum()
                    * 1000
                )

            info.update(
                stop=a[z, 0],
                from_request=dist(j),
                from_input=dist(600),
                from_trigger=dist(j - 20),
            )
    return info


def checks():
    p = np.zeros((21, 2))
    for hands in [[(PALM, p)] * 2, [(PALM, p)]]:
        assert not any(
            a
            for a, b in gate(
                [
                    (i / 10, combine(hands, [(PALM, p)] if len(hands) == 1 else []))
                    for i in range(8)
                ]
            )
        )
    assert not any(
        a for a, b in gate([(i / 10, combine([], [(PALM, p)])) for i in range(8)])
    )
    result = {}
    for name, seq, key in [
        ("key", [PALM], True),
        ("primary", [FIST, PALM], False),
        ("crop", combine([(PALM, p)], [(FIST, p)]), False),
    ]:
        r = motion([(0, seq)], True, key)
        assert r["request"] == 1.24 and r["stop"] > 1.24 and not r["events"][-1][4]
        result[name] = r
    save("checks", result)


def audit(name, images, model):
    data = {}
    for mode in ["full", "fixed", "auto"]:
        algo = Search(mode, model)
        seq = []
        rows = []
        for t, x, sampled in images:
            begin = time.perf_counter()
            hands, calls, n = algo.run(x)
            ms = (time.perf_counter() - begin) * 1000
            seq.append((t, hands))
            rows.append(
                dict(
                    t=t,
                    sample=sampled,
                    hands=[vars(q) for q in hands],
                    ms=ms,
                    calls=calls,
                    primary=n,
                )
            )
        for row, (p, s) in zip(rows, gate(seq)):
            row.update(palm=bool(p), stop=bool(s))

        def counts(rs):
            return dict(
                n=len(rs),
                seen=sum(bool(r["hands"]) for r in rs),
                open=sum(
                    any(a["label"] in ("Open_Palm", "proposal") for a in r["hands"])
                    for r in rs
                ),
                closed=sum(
                    any(a["label"] == "Closed_Fist" for a in r["hands"]) for r in rs
                ),
                approval=sum(r["palm"] for r in rs),
                stop=sum(r["stop"] for r in rs),
                multi=sum(len(r["hands"]) > 1 for r in rs),
            )

        d = dict(
            rows=rows,
            all=counts(rows),
            sample=counts([r for r in rows if r["sample"]]),
            calls=sum(r["calls"] for r in rows),
            cost=np.percentile([r["ms"] for r in rows], [50, 95, 100]).tolist(),
        )
        if name != "typing" or d["all"]["approval"] or d["all"]["stop"]:
            d["idle"] = motion(seq, False)
            d["armed"] = motion(seq, True)
        data[mode] = d
    save(name, data)
    print(name, len(images), flush=True)


if __name__ == "__main__":
    assert platform.system() == "Windows"
    files = [assets / f for f in [*windows, "gesture.task"]] + [
        Path(__file__).relative_to(Path.cwd()),
        Path("scripts/review_trials.py"),
        *Path("src").rglob("*.py"),
    ]
    save(
        "pre",
        dict(
            revision=sys.argv[1],
            started=time.time(),
            python=sys.version,
            versions={p: metadata.version(p) for p in ["numpy", "mediapipe", "mujoco"]},
            opencv=cv2.__version__,
            sha256={p.as_posix(): digest(p) for p in files},
            windows=windows,
            dt=DT,
            delay=0.04,
            num_hands=2,
            mode="IMAGE",
            fps="native except typing 10Hz",
        ),
    )
    table = estimate(render([]))
    checks()
    with vision.GestureRecognizer.create_from_options(
        vision.GestureRecognizerOptions(
            base_options=mp.tasks.BaseOptions(
                model_asset_path=str(assets / "gesture.task")
            ),
            num_hands=2,
        )
    ) as model:
        for file, parts in windows.items():
            cap = cv2.VideoCapture(str(assets / file), cv2.CAP_FFMPEG)
            fps = cap.get(5)
            due = i = 0
            frames = {k: [] for k in parts}
            while cap.grab():
                t = i / fps
                i += 1
                if t >= max(b for a, b in parts.values()):
                    break
                sample = t + (0 if "typing" in parts else 1e-9) >= due
                if sample:
                    due += 0.1
                if not sample and "typing" in parts:
                    continue
                for k, (a, b) in parts.items():
                    if a <= t < b:
                        ok, x = cap.retrieve()
                        assert ok
                        frames[k].append((t, x, sample))
            cap.release()
            for k, images in frames.items():
                if k in ("miss", "holdout", "signS", "lower"):
                    tiles = []
                    for t, x, s in images:
                        y = cv2.resize(x, (300, 180))
                        cv2.rectangle(y, (195, 54), (299, 131), (0, 255, 255), 1)
                        cv2.putText(
                            y,
                            ("+" if s else "") + str(round(t, 3)),
                            (8, 22),
                            0,
                            0.6,
                            (0, 255, 255),
                            2,
                        )
                        tiles.append(y)
                    while len(tiles) % 3:
                        tiles.append(np.zeros_like(tiles[0]))
                    cv2.imwrite(
                        str(out / (k + ".jpg")),
                        np.vstack(
                            [
                                np.hstack(tiles[i : i + 3])
                                for i in range(0, len(tiles), 3)
                            ]
                        ),
                    )
                audit(k, images, model)
