"""시뮬레이션 없이 등록 목표의 유지 여부와 명령 진입 시간을 비교한다."""
import argparse
import csv
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from eye_level_arm.control.motion import can_keep_standing, standing_entry
from eye_level_arm.run import CFG, EYES, Scenario, StopTorqueModel, plan_move, segment_ok


def inputs(dense):
    for origin in ("sit", "recline"):
        if dense:
            for i in range(141):
                yield origin, 150+i/4, "grid"
            for i in range(701):
                yield origin, 150+i/20, "edge"
        else:
            for h in (150, 161.38, 167.39, 183.2, 184, 185):
                yield origin, h, "sample"


def offsets(mode):
    if mode == "grid":
        for i in range(-8, 9):
            yield 0, i*2.5, 0
    else:
        for dy in (-20, 0, 20):
            for dz in (-20, 20):
                yield dy, dz, .5 if dz > 0 else -.5


def screen(args):
    origin, height, mode = args
    scene = Scenario(height_cm=height)
    stored, gaze = scene.stored
    ceiling = Scenario(height_cm=185).stored[0][2]
    ratio = StopTorqueModel().ratio
    eye = np.array(EYES[origin][0], float)
    eye[1:] += scene.offset[origin]
    start = plan_move(np.radians(CFG["pose_deg"]["sit"]), eye, EYES[origin][1], segment_ok, ratio)
    if start.result != "ok":
        raise ValueError((origin, height, start.reason))
    first = plan_move(start.q_goal, stored, gaze, segment_ok, ratio)
    rows = []
    for dy, dz, noise in offsets(mode):
        actual_z = stored[2]+dz/1000
        measured = (stored[0], stored[1]+dy/1000, actual_z+noise/1000)
        row = dict(mode=mode, origin=origin, height_cm=height, dy_mm=dy, dz_mm=dz,
                   noise_z_mm=noise, above_185=int(actual_z > ceiling+1e-12),
                   result="first_refused", entry_s=None, drop_mm=None)
        rows.append(row)
        if first.result != "ok":
            continue
        correction = plan_move(start.q_goal, measured, gaze, segment_ok, ratio)
        if correction.result != "ok":
            row["result"] = "refused"
        elif can_keep_standing(first.q_goal, measured, correction.drop_mm, correction.q_goal):
            row.update(result="keep", drop_mm=correction.drop_mm,
                       entry_s=round(standing_entry(first, measured, correction.drop_mm), 6))
        else:
            row["result"] = "replan"
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--dense", action="store_true")
    parser.add_argument("--jobs", type=int, choices=range(1, 5), default=1)
    args = parser.parse_args()
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = [row for group in pool.map(screen, inputs(args.dense)) for row in group]
    with args.out.open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for key in sorted({(r["mode"], r["origin"], r["above_185"]) for r in rows}):
        group = [r for r in rows if (r["mode"], r["origin"], r["above_185"]) == key]
        print(key, Counter(r["result"] for r in group),
              "max entry", max((r["entry_s"] for r in group if r["result"] == "keep"), default=None))
