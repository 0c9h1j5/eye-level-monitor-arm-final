"""평가 CSV에서 판별 결과 띠와 요구별 만족 수를 그린다."""
import argparse
import csv
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]


def draw(rows, font):
    assert [int(row["seed"]) for row in rows] == list(range(100, 130))
    ink, teal, red = "#132d46", "#006e65", "#ad3927"
    image = Image.new("RGB", (1580, 990), "#f6f9fc")
    pen = ImageDraw.Draw(image)

    def label(x, y, value, size=28, color=ink, anchor="lm"):
        pen.text((x, y), value, font=ImageFont.truetype(font, size), fill=color, anchor=anchor)

    label(55, 62, "눈높이 모니터암   /   12일차 30판 모의 평가", 46)
    label(1525, 62, "v0.9     ·     2026. 12. 29", 28, ink, "rm")
    label(55, 132, "시드별 결과     O  기존 채점과 표본 간격 만족      X  서기 화면 기울기 오차 10° 초과")
    for i, r in enumerate(rows):
        x = 79 + 49*i
        ok = int(r["passed_with_samples"])
        pen.rectangle((x-23, 168, x+23, 221), teal if ok else red)
        label(x, 196, "O" if ok else "X", 27, "white", "mm")
        label(x, 248, r["seed"], 23, ink, "mm")
    names = ("R-01   거리", "R-02   기준선 오차", "R-03   진입 시간", "R-11   정지",
             "R-12   재개", "R-14   화면 기울기 오차", "R-15   J2~4 토크 계산", "R-18   단절 후 하강",
             "R-08   책상·물건 표본", "R-10   사람 표본")
    for i, name in enumerate(names):
        y = 320 + 58*i
        n = (sum(r[name[:4]] == "합격" for r in rows) if i < 8 else
             sum(int(r[("item" if i == 8 else "person")+"_sample_pass"]) for r in rows))
        label(55, y, name)
        pen.rectangle((390, y-15, 1380, y+15), "#dbe3ea")
        pen.rectangle((390, y-15, 390+33*n, y+15), teal if i < 8 else "#446889")
        label(1525, y, f"{n}/30", 30, ink, "rm")
    label(55, 933, "R-08·10은 0.1초 간격의 단순 형상 측정만 집계했다. 실제 접촉 여부와 안전 요구 전체는 미판정이다.", 26)
    image.save(ROOT/"docs/img/generated/eval30/results.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", default="/System/Library/Fonts/AppleSDGothicNeo.ttc")
    with (ROOT/"logs/eval_v09/results.csv").open(encoding="utf-8") as f:
        draw(list(csv.DictReader(f)), parser.parse_args().font)
