"""시드 0 원본 무음 영상과 저장된 기록만으로 발표본과 전체 시간표를 만든다."""
import argparse
import csv
import json
from functools import lru_cache
from pathlib import Path

import imageio_ffmpeg as ffmpeg
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "docs/demo"
STATES = {
    "S1": ("대기", "#50778b"), "S2": ("제안", "#986633"),
    "S3": ("이동", "#087568"), "S6": ("PC 단절", "#633c8a"),
    "S9": ("정지 입력", "#c83c30"),
}
SIZE = (1280, 720)
FPS = 10


@lru_cache
def font(size):
    apple = Path("/System/Library/Fonts/AppleSDGothicNeo.ttc")
    if apple.exists():
        return ImageFont.truetype(str(apple), size, index=6)
    return ImageFont.truetype("malgunbd.ttf", size)


def table(path):
    with path.open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def captions(rows):
    """표본 번호로 시각을 맞춘다. 정지 입력과 정지 해제 자막은 잠시 겹친다."""
    labels = {"recline": "기댐", "stand": "일어섬", "sit": "다시 앉음"}
    cues = {}
    for i, (prev, row) in enumerate(zip(rows, rows[1:]), 1):
        if prev["posture"] != row["posture"]:
            cues[i] = labels[row["posture"]]
        if prev["button"] == "0" and row["button"] == "1":
            cues[i] = "정지 입력"
        if prev["link"] == "1" and row["link"] == "0":
            loss = i
            cues[i] = "PC 끊김"
    events = map(json.loads, (DATA / "events.jsonl").read_text(encoding="utf-8").splitlines())
    for event in events:
        if event.get("palm"):
            i = round(event["t"] * FPS)
            cues[i] = "손바닥, 정지 풀림" if rows[i-1]["state"] == "S9" else "손바닥"
    rest = next(r for r in table(DATA / "score.csv") if "쉬는 자세 도착" in r["item"])
    arrival = loss + round(float(rest["value"]) * FPS)
    cues[arrival] = "쉬는 자세 도착"
    return sorted(cues.items()), arrival + 37


def annotate(frame, row, i, cues):
    draw = ImageDraw.Draw(frame)
    state = row["state"]
    name, color = STATES[state]
    draw.rounded_rectangle((14, 12, 574, 94), 12, "#10293f")
    draw.rounded_rectangle((25, 23, 210, 83), 8, color)
    draw.text((117, 53), f"{name}  {state}", "white", font(27), anchor="mm")
    for x, label, value in (
        (252, "시드", "0"), (343, "시각", row["t"] + "초"),
        (483, "눈–화면 거리", f'{float(row["dist_m"])*1000:.1f} mm'),
    ):
        draw.text((x, 34), label, "#bfdbec", font(19), anchor="mm")
        draw.text((x, 66), value, "white", font(26), anchor="mm")
    active = [label for start, label in cues if start <= i < start + 25]
    for j, label in enumerate(reversed(active)):
        y = 650 - j * 80
        draw.rounded_rectangle((32, y-35, 318, y+35), 12, "#10293f")
        draw.rectangle((48, y-16, 53, y+16), "#67ecce")
        draw.text((180, y), label, "white", font(34), anchor="mm")


def timeline(rows, path):
    states = table(ROOT / "logs/run_0.csv")
    image = Image.new("RGB", (1440, 500), "#f8fafc")
    draw = ImageDraw.Draw(image)

    def x(t):
        return 80 + 11 * float(t)

    def y(d):
        return 409 - float(d) * 245

    def label(a, b, text, size=23):
        draw.text((a, b), text, "#172e44", font(size), anchor="mm")

    label(190, 39, "시드 0   /   눈–화면 거리 (m)", 26)
    draw.rectangle((359, 27, 388, 50), "#c7eddf")
    label(495, 39, "목표 0.50~0.70 m")
    draw.rectangle((80, y(.7), 1400, y(.5)), "#c7eddf")
    for v in (.2, .5, .7, 1, 1.3):
        draw.line((80, y(v), 1400, y(v)), "#cad5df")
        label(40, y(v), str(v))
    for t in range(0, 121, 10):
        draw.line((x(t), 75, x(t), 423), "#dfe5eb")
        label(x(t), 454, f"{t}초")
    draw.line([(x(r["t"]), y(r["dist_m"])) for r in rows], "#112d52", width=4)
    for i, (state, (name, color)) in enumerate(STATES.items()):
        a = 606 + 164*i
        draw.rounded_rectangle((a, 15, a+155, 62), 8, color)
        draw.text((a+77, 39), f"{name} {state}", "white", font(22), anchor="mm")
    for a, b in zip(states, states[1:]+[dict(t_s=120)]):
        draw.rectangle((x(a["t_s"]), 380, x(b["t_s"]), 418), STATES[a["state"]][1])
    image.save(path)


def edit(source, out):
    rows = table(DATA / "trace.csv")
    cues, count = captions(rows)
    out.mkdir(parents=True, exist_ok=True)
    target = out / "demo_0.mp4"
    if source.resolve() == target.resolve():
        raise ValueError("원본과 출력 경로를 분리하세요.")
    reader = ffmpeg.read_frames(str(source), output_params=["-vf", "scale=1280:720"])
    meta = next(reader)
    if meta["fps"] != FPS or meta["source_size"] != (960, 540) or meta["duration"] < 120:
        raise ValueError("시드 0 원본 영상이 필요합니다.")
    writer = ffmpeg.write_frames(str(target), SIZE, fps=FPS, codec="libx264",
                                  quality=None, output_params=["-crf", "17", "-movflags", "+faststart"])
    writer.send(None)
    try:
        for i in range(count):
            frame = Image.frombytes("RGB", SIZE, next(reader))
            annotate(frame, rows[i], i, cues)
            writer.send(frame.tobytes())
    finally:
        writer.close()
        reader.close()
    timeline(rows, out / "timeline_0.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    edit(args.source, args.out)
