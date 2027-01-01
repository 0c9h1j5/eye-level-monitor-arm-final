"""Download public test media and model bundles locally. Never open a capture device."""

import hashlib
import time
import urllib.error
import urllib.request
from pathlib import Path

BASE = "https://storage.googleapis.com/mediapipe-models/"
FILES = {
    "Fist_picture.jpg": "https://upload.wikimedia.org/wikipedia/commons/7/72/Fist_picture.jpg",
    "Typing_hands.jpg": "https://upload.wikimedia.org/wikipedia/commons/c/cd/Typing_hands.jpg",
    "typing.webm": "https://upload.wikimedia.org/wikipedia/commons/a/a3/Speed_typing_with_dvorak.webm",
    "cup.jpg": "https://upload.wikimedia.org/wikipedia/commons/0/0a/Closeup_of_hands_holding_open_novel_and_coffee_cup_(41535382581).jpg",
    "closed.jpg": "https://upload.wikimedia.org/wikipedia/commons/7/7c/Closed_fist.jpg",
    "rock.png": "https://upload.wikimedia.org/wikipedia/commons/7/7e/Rock-paper-scissors_(rock).png",
    "palm.png": "https://upload.wikimedia.org/wikipedia/commons/d/d0/Right_Hand_Palm.png",
    "fist.jpg": "https://upload.wikimedia.org/wikipedia/commons/a/a6/Clenched_fist.jpg",
    "portrait.png": "https://raw.githubusercontent.com/scikit-image/scikit-image/v0.24.0/skimage/data/astronaut.png",
    "gesture.task": BASE
    + "gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task",
    "face.task": BASE
    + "face_landmarker/face_landmarker/float16/1/face_landmarker.task",
    "pose.task": BASE
    + "pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task",
    "game.webm": "https://upload.wikimedia.org/wikipedia/commons/f/fd/Rock,_Paper,_Scissors.webm",
    "news.webm": "https://upload.wikimedia.org/wikipedia/commons/a/a1/Gedankenspiel,_Fist_Bump_statt_Handschlag_-_Tagesschau.webm",
}


EXPECTED = {
    "Fist_picture.jpg": "980fdb59437e3593d429fc6e06678a160511187449c41135d06a884965e6541f",
    "Typing_hands.jpg": "a032e26897771366bf777c8b3041e52b615ecd354fb8737de2979b286a2c07e6",
    "typing.webm": "bbc9fe9db38e455523893f29d0df74272c1ae70eccafcd60996fea3d906313f0",
    "rock.png": "873f968a1c80cf7ba43f2752cc153f0be5113f3a48ef61676af8e252e5dd8e0c",
    "closed.jpg": "0e9b6332547e6fd3ba39be1dd5d10d3710eaf44d8217a5bedde8bcb803475fc9",
    "cup.jpg": "1047537b722507ade2b1fd597887a574519d10ea8bcfccdbe3cd6592695820f8",
    "portrait.png": "88431cd9653ccd539741b555fb0a46b61558b301d4110412b5bc28b5e3ea6cb5",
    "palm.png": "2456fd263914f7b6c9109edc5056d994c7ca140fad3c567d2edf0f5422a42e22",
    "fist.jpg": "c2ac81acf9100f66dbe6a2c2e6c557dbd6c5757eadaad92843640fab536b1ac0",
    "gesture.task": "97952348cf6a6a4915c2ea1496b4b37ebabc50cbbf80571435643c455f2b0482",
    "face.task": "64184e229b263107bc2b804c6625db1341ff2bb731874b0bcc2fe6544e0bc9ff",
    "pose.task": "59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a",
    "game.webm": "4d5fec8680b67ee63ae118ab58abf55d53c20a87c1d8e56dda83e484a0e95e17",
    "news.webm": "adce80e61fa9043116d687bc8f223a9083c63dbdb7b821238331e14d4ee48b25",
}


def fetch(item):
    name, url = item
    path = Path("results/assets") / name
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        req = urllib.request.Request(
            url, headers={"User-Agent": "EyeLevelArm/1.1 (academic offline evaluation)"}
        )
        for attempt in range(3):
            try:
                with urllib.request.urlopen(req, timeout=100) as stream:
                    data = stream.read()
                break
            except urllib.error.HTTPError as exc:
                if exc.code != 429 or attempt == 2:
                    raise
                delay = int(exc.headers.get("Retry-After", "60"))
                print(name, "rate limit, wait", delay, flush=True)
                time.sleep(delay)
    else:
        data = path.read_bytes()
    actual = hashlib.sha256(data).hexdigest()
    if actual != EXPECTED[name]:
        raise ValueError(f"{name} unexpected SHA-256 {actual}")
    if not path.exists():
        path.write_bytes(data)
    print(name, actual, flush=True)


if __name__ == "__main__":
    for item in FILES.items():
        fetch(item)
