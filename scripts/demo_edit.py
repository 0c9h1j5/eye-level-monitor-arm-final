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
    """시드 0의 사건 시각은 그대로 두고 짧은 두 구간만 다음 동작과 묶는다."""
    events = [json.loads(line) for line in (DATA / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    palms = [round(e["t"] * FPS) for e in events if e.get("palm")]
    changes = [i for i in range(1, len(rows)) if rows[i]["posture"] != rows[i-1]["posture"]]
    button = next(i for i, row in enumerate(rows) if row["button"] == "1")
    loss = next(i for i, row in enumerate(rows) if row["link"] == "0")
    rest = next(r for r in table(DATA / "score.csv") if "쉬는 자세 도착" in r["item"])
    arrival = loss + round(float(rest["value"]) * FPS)
    if (palms, changes, button, loss, arrival) != ([10, 435, 510], [120, 250, 380, 460], 420, 530, 713):
        raise ValueError("시드 0의 사건 시각이 달라졌습니다. 설명을 다시 확인하세요.")
    cues = [
        (0, "접힌 상태에서 출발해요", "기다리다가 1초에 손바닥 신호를 받고 움직여요"),
        (25, "화면이 눈앞으로 와요", "눈과의 거리 50~70cm, 눈높이 오차 ±3cm를 목표로 관절 각도를 계산해요"),
        (61, "앉은 눈높이에 맞췄어요", "화면을 멈추고 눈과 어깨 위치가 바뀌는지 살펴요"),
        (120, "의자에 기대기 시작해요", "눈과 어깨가 움직이는 동안 기다렸다가 새 자세를 1초 유지하면 따라가요"),
        (145, "기댄 자세에 맞춰 화면을 옮겨요", "눈 위치와 시선 방향으로 화면을 놓을 곳과 기울기를 계산해요"),
        (199, "기댄 자세에 맞췄어요", "화면을 멈추고 다음 자세 변화를 기다려요"),
        (250, "자리에서 일어나요", "25.1초에 미리 저장한 서기 눈높이를 향해 출발해요"),
        (275, "서 있는 눈높이를 다시 확인해요", "새 눈 위치로 다시 계산해도 목표 관절 각도는 같아요"),
        (295, "서 있을 때도 눈높이에 맞췄어요", "눈과 화면 사이 거리는 약 54cm예요"),
        (380, "다시 앉아요", "앉은 자세를 1초 유지하면 화면이 따라가요"),
        (405, "앉은 눈높이로 화면을 내려요", "40.5초에 새 눈높이에 맞춰 출발해요"),
        (420, "이동 중 정지를 눌렀어요", "0.5초 만에 멈춰요 (기준 1초 이내)"),
        (435, "손바닥으로 정지를 풀었어요", "바로 움직이지 않고 “맞출까요?”라고 다시 물어요"),
        (460, "기댔지만 화면은 그대로예요", "다시 승인을 받을 때까지 기다려요"),
        (510, "대본에서 다시 손바닥 신호를 줬어요", "승인을 받아 기댄 자세에 맞춰 다시 움직여요"),
        (530, "PC 연결이 끊겼어요", "신호가 끊긴 걸 감지해 0.8초 만에 멈춰요"),
        (545, "화면을 천천히 내려요", "PC 연결이 끊긴 뒤 18.3초 만에 쉬는 각도에 들어가요"),
        (713, "71.3초에 쉬는 각도에 들어왔어요", "71.8초에 멈췄어요. PC를 다시 연결하고 손바닥으로 승인해야 해요"),
    ]
    count = 75 * FPS
    starts = [cue[0] for cue in cues] + [count]
    if starts[0] != 0 or any(b - a < 1.5 * FPS for a, b in zip(starts, starts[1:])):
        raise ValueError("모든 설명은 1.5초 이상 보여야 합니다.")
    return cues, count


def annotate(frame, row, i, cues):
    draw = ImageDraw.Draw(frame)
    state = row["state"]
    name, color = STATES[state]
    draw.rounded_rectangle((14, 12, 464, 76), 12, "#10293f")
    draw.rounded_rectangle((21, 19, 170, 69), 8, color)
    draw.text((96, 44), f"{name}  {state}", "white", font(24), anchor="mm")
    for x, label, value in (
        (202, "시드", "0"), (278, "시각", row["t"] + "초"),
        (395, "눈–화면 거리", f'{float(row["dist_m"])*1000:.1f} mm'),
    ):
        draw.text((x, 29), label, "#bfdbec", font(19), anchor="mm")
        draw.text((x, 56), value, "white", font(24), anchor="mm")
    # 장면 전체를 위에 두고 아래 여백에만 설명을 넣는다.
    canvas = Image.new("RGB", SIZE, "#10293f")
    canvas.paste(frame, (112, 0))
    draw = ImageDraw.Draw(canvas)
    _, title, detail = next(cue for cue in reversed(cues) if cue[0] <= i)
    notice = "11일차 모의시험 · 사람과 손 신호는 대본 입력"
    draw.rectangle((32, 615, 38, 699), "#67ecce")
    draw.text((58, 637), title, "white", font(41), anchor="lm")
    draw.text((58, 684), detail, "#d8ebf5", font(31), anchor="lm")
    draw.text((1240, 637), notice, "#80e7d5", font(23), anchor="rm")
    return canvas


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
    label(496, 39, "맞춤 뒤 거리 목표 0.50~0.70 m", 16)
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
    reader = ffmpeg.read_frames(str(source), output_params=["-vf", "scale=1056:594"])
    meta = next(reader)
    if meta["fps"] != FPS or meta["source_size"] != (960, 540) or meta["duration"] < 120:
        raise ValueError("시드 0 원본 영상이 필요합니다.")
    writer = ffmpeg.write_frames(str(target), SIZE, fps=FPS, codec="libx264",
                                  quality=None, output_params=["-crf", "17", "-movflags", "+faststart"])
    writer.send(None)
    try:
        for i in range(count):
            frame = Image.frombytes("RGB", (1056, 594), next(reader))
            frame = annotate(frame, rows[i], i, cues)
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
