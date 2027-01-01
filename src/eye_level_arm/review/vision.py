"""Offline video only. Coordinates are optical Z in metres and pixels (u right, v down)."""

from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from eye_level_arm.interfaces import PersonState
from eye_level_arm.io.sim import ArmSim


@dataclass(frozen=True)
class Camera:
    origin: np.ndarray
    axes: np.ndarray
    fov: float

    def world(self, pixels, z, shape):
        h, w = shape
        f = h / (2 * np.tan(np.deg2rad(self.fov / 2)))
        xy = (np.asarray(pixels) - [(w - 1) / 2, (h - 1) / 2]) / f
        rays = np.concatenate((xy, np.ones_like(xy[..., :1])), axis=-1)
        return self.origin + (rays * np.asarray(z)[..., None]) @ self.axes.T

    def local(self, world):
        return (world - self.origin) @ self.axes


def lens(origin, pitch, fov):
    c, s = np.cos(pitch), np.sin(pitch)
    return Camera(
        np.array(origin), np.array([[-1, 0, 0], [0, s, -c], [0, -c, -s]]), fov
    )


BASE = lens([0, -0.07421, 0.06931], -np.arcsin(0.27250), 90)


class Mount:
    def __init__(self):
        self.arm = ArmSim(np.zeros(6))

    def screen(self, capture_q):
        self.arm.data.qpos[:] = capture_q
        center, _ = self.arm.screen()
        rotation = self.arm.data.site("panel").xmat.reshape(3, 3)
        cam = lens([0, -0.0026, 0.1915], np.radians(18), 70)
        return Camera(center + rotation @ cam.origin, rotation @ cam.axes, cam.fov)


@dataclass(frozen=True)
class Hand:
    label: str
    score: float
    extended: int
    tight: bool = True


def observation(category, points):
    p = np.array([(a.x, a.y, a.z) for a in points])
    tip = np.linalg.norm(p[8::4] - p[0], axis=1)
    pip = np.linalg.norm(p[6::4] - p[0], axis=1)
    return Hand(
        category.category_name,
        category.score,
        count_extended(points),
        bool(np.all(tip < 0.95 * pip)),
    )


def count_extended(points):
    p = np.array([(a.x, a.y, a.z) for a in points])
    tip = np.arange(8, 21, 4)
    long = np.linalg.norm(p[tip] - p[0], axis=1) > 1.18 * np.linalg.norm(
        p[tip - 2] - p[0], axis=1
    )
    return int(long.sum())


class Signals:
    """Release requires observed neutral frames. Loss, ambiguity or stop disarms approval."""

    def __init__(self):
        self.last = -np.inf
        self.first = True
        self.reset()

    def reset(self):
        self.neutral = self.start = None
        self.duration = 0.29
        self.armed = False
        self.candidate = False

    def update(self, t, hands, valid, button=False):
        folded = any(h.label == "None" and h.extended == 0 for h in hands)
        confirm = 0 < t - self.last <= 0.16 and self.candidate
        fist = any(
            (h.label == "Closed_Fist" and h.score >= 0.45)
            or (h.extended == 0 and h.label == "Closed_Fist")
            or (h.extended == 0 and h.label == "None" and (h.tight or confirm))
            for h in hands
        )
        fresh = np.isfinite(t) and t > self.last
        if t - self.last > 0.16:
            self.reset()
        if fresh:
            self.last = t
        if not fresh or not valid or button or fist or len(hands) > 1:
            if hands or button:
                self.first = False
            self.reset()
            return False, fist
        self.candidate = folded or any(
            h.label == "Open_Palm" and h.extended == 4 for h in hands
        )
        neutral = (
            len(hands) == 1
            and hands[0].label in ("Victory", "Thumb_Up")
            and hands[0].score >= 0.75
        )
        if neutral or (not hands and self.first):
            self.start = None
            if self.neutral is None:
                self.neutral = t
            self.armed |= t - self.neutral >= 0.19
            return False, False
        self.neutral = None
        if not hands:
            self.start = None
            return False, False
        self.first = False
        h = hands[0]
        if (
            h.label != "Open_Palm"
            or not 0.55 <= h.score <= 1
            or h.extended != 4
            or not self.armed
        ):
            self.start = None
            return False, False
        if self.start is None:
            self.start = t
            self.duration = 0.29
        if h.score < 0.8:
            self.duration = 0.69
        if t - self.start < self.duration:
            return False, False
        self.reset()
        return True, False


@dataclass
class Features:
    hands: list
    # irises, eye corner midpoints, shoulders, nose
    uv: np.ndarray | None = None
    blink: bool = False
    pitch: float = 0.0


def features(frame, models):
    import cv2
    import mediapipe as mp

    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
    g, face, pose = models
    r = g.recognize(image)
    out = Features(
        [observation(c[0], p) for c, p in zip(r.gestures, r.hand_landmarks) if c]
    )
    f, b = face.detect(image), pose.detect(image)
    if len(f.face_landmarks) != 1 or len(b.pose_landmarks) != 1:
        return out
    lm, body = f.face_landmarks[0], b.pose_landmarks[0]
    if min(body[i].visibility for i in (11, 12)) < 0.6:
        return out
    size = np.array(rgb.shape[1::-1])

    def pixel(a):
        return np.array([a.x, a.y]) * size

    corners = [(pixel(lm[i]) + pixel(lm[j])) / 2 for i, j in [(33, 133), (362, 263)]]
    out.uv = np.array(
        [
            pixel(lm[468]),
            pixel(lm[473]),
            *corners,
            pixel(body[11]),
            pixel(body[12]),
            pixel(lm[1]),
        ]
    )
    out.blink = any(
        c.category_name.startswith("eyeBlink") and c.score > 0.5
        for c in f.face_blendshapes[0]
    )
    rot = f.facial_transformation_matrixes[0][:3, :3]
    out.pitch = np.arctan2(rot[2, 1], rot[2, 2])
    return out


def video(path, assets=Path("results/assets"), hz=10, *, tiled=False):
    import cv2
    import mediapipe as mp
    from mediapipe.tasks.python import vision

    file = Path(path).resolve(strict=True)
    if not file.is_file() or file.suffix.lower() not in {
        ".webm",
        ".mp4",
        ".avi",
        ".mov",
    }:
        raise ValueError("recorded file required")
    with ExitStack() as stack:
        cap = cv2.VideoCapture(str(file), cv2.CAP_FFMPEG)
        stack.callback(cap.release)
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not np.isfinite(fps) or fps <= 0:
            raise ValueError(file)
        models = []
        for name, cls, kwargs in [
            ("gesture", "GestureRecognizer", dict(num_hands=2)),
            (
                "face",
                "FaceLandmarker",
                dict(
                    num_faces=2,
                    output_face_blendshapes=True,
                    output_facial_transformation_matrixes=True,
                ),
            ),
            ("pose", "PoseLandmarker", dict(num_poses=2)),
        ]:
            opts = getattr(vision, cls + "Options")(
                base_options=mp.tasks.BaseOptions(
                    model_asset_path=str(assets / (name + ".task"))
                ),
                **kwargs,
            )
            models.append(
                stack.enter_context(getattr(vision, cls).create_from_options(opts))
            )
        i = due = 0
        while cap.grab():
            t = i / fps
            i += 1
            if t + 1e-9 < due:
                continue
            ok, frame = cap.retrieve()
            if not ok:
                raise ValueError("missing video frame")
            if tiled:
                # Review fixture packs two independent views without saving intermediate crops.
                if frame.shape[:2] != (512, 1024):
                    raise ValueError("expected two 512px tiles")
                ft = features(frame[:, :512], models)
                ft.hands = features(frame[:, 512:], models).hands
                if ft.uv is not None:
                    # Known crop of the synthetic 640x360 base imager.
                    ft.uv = ft.uv * 0.45 + [215, 58]
                yield t, ft, (360, 640)
            else:
                yield t, features(frame, models), frame.shape[:2]
            due += 1 / hz


def locate(t, ft, depth, camera):
    """Require co-registered depth. Eye rotation stays a diagnostic, never a target."""
    if ft.uv is None or depth is None or not np.isfinite(ft.pitch):
        return None
    samples = []
    for u, v in ft.uv:
        if not (2 <= u < depth.shape[1] - 3 and 2 <= v < depth.shape[0] - 3):
            return None
        x, y = round(u), round(v)
        z = depth[y - 2 : y + 3, x - 2 : x + 3]
        z = z[np.isfinite(z) & (z > 0.12) & (z < 2.0)]
        if len(z) < 15 or np.ptp(z) > 0.08:
            return None
        samples.append(np.median(z))
    xyz = camera.world(ft.uv, samples, depth.shape)
    raw, anchor = xyz[:2].mean(0), xyz[2:4].mean(0)
    if not 0.035 < np.linalg.norm(xyz[2] - xyz[3]) < 0.095:
        return None
    if not 0.16 < np.linalg.norm(xyz[4] - xyz[5]) < 0.65:
        return None
    eye = anchor if ft.blink else anchor + 0.15 * (raw - anchor)
    # Face model +Z normal, OpenGL y-up. Quantize posture, ignore iris-only motion.
    normal = camera.axes @ [0, np.sin(ft.pitch), -np.cos(ft.pitch)]
    angle = np.radians(32) if normal[2] > np.sin(np.radians(20)) else 0.0
    gaze = (0.0, np.cos(angle), np.sin(angle))
    return PersonState(
        True, t, tuple(eye), gaze, tuple(xyz[4]), tuple(xyz[5]), False, False, False
    ), raw
