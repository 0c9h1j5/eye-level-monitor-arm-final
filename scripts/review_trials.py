"""Windows offline benchmark. Fixtures produce pixels/depth or scores, never feed world labels."""

import csv
import json
from pathlib import Path

import numpy as np

from eye_level_arm.review.depth import estimate, render
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.review.servo import compare
from eye_level_arm.review.vision import BASE, Features, Hand, Signals, locate
from eye_level_arm.run import (
    DT,
    alignment_checks,
    alignment_error,
    first_stable_entry,
    run,
)

PALM = Hand("Open_Palm", 0.93, 4)
FIST = Hand("Closed_Fist", 0.81, 0)
OBJECTS = [
    ("cylinder", [0.24, -0.34, 0.0755], [0.04, 0.07]),
    ("box", [-0.05, -0.42, 0.0205], [0.17, 0.06, 0.015]),
]
INTRUDER = ("box", [0, -0.19, 0.22], [0.07, 0.07, 0.215])
DEPTH = np.full((360, 640), 0.78, dtype=np.float32)


def fixture(hands, shift=0, blink=False):
    pixels = np.array(
        [
            [312, 131],
            [327, 131],
            [312, 131],
            [327, 131],
            [275, 184],
            [364, 184],
            [320, 143],
        ],
        float,
    )
    pixels[:2, 0] += shift
    return Features(hands, pixels, blink)


def labelled():
    cases = {
        "typing": [Hand("Open_Palm", 0.62, 2)],
        "cup": [Hand("Open_Palm", 0.87, 1)],
        "backlit": [Hand("Open_Palm", 0.41, 4)],
        "two": [PALM, PALM],
        "occlusion": [],
        "turn": [PALM, PALM, FIST],
        "stop": [FIST],
        "weak": [Hand("Closed_Fist", 0.34, 0)],
        "ambiguous": [Hand("None", 0.9, 0)],
        "approval": [PALM],
    }
    rows = []
    for name, hands in cases.items():
        s = Signals()
        base = [0, 0]
        filtered = [0, 0]
        for i in range(14):
            current = [] if i < 4 else hands
            if name == "turn":
                current = [hands[min(2, i - 4)]] if i >= 4 else []
            for h in current:
                base[0] += int(h.label == "Open_Palm")
                base[1] += int(h.label == "Closed_Fist")
            palm, stop = s.update(i / 10, current, name != "occlusion")
            filtered[0] += int(palm)
            filtered[1] += int(stop)
        stop_expected = name in ("turn", "stop", "weak", "ambiguous")
        rows.append(
            dict(
                case=name,
                raw=base,
                fused=filtered,
                false_starts=[
                    int(name != "approval" and x[0] > 0) for x in (base, filtered)
                ],
                missed=[int(stop_expected and not x[1]) for x in (base, filtered)],
            )
        )
    return rows


def trajectory(q, p, speed, stop):
    """Report residual motion separately from a second speed excursion."""
    if stop is None or len(q) - stop < 501:
        return dict(restarted=None, drift_deg=None, drift_mm=None)
    return dict(
        restarted=bool(
            np.max(speed[stop:]) >= 0.5
            or np.ptp(np.degrees(q[stop + 250 :]), axis=0).max() > 0.05
            or np.ptp(p[stop + 250 :], axis=0).max() > 0.0001
        ),
        drift_deg=float(np.max(np.abs(np.degrees(q[stop:] - q[stop])))),
        drift_mm=float(np.linalg.norm(np.diff(p[stop:], axis=0), axis=1).sum() * 1000),
    )


def trial(case, table, blocked, fast=False):
    trigger = 1.8 if case == "late" else 1.5
    onset = trigger - (
        0.09 if case == "late" else 0.04 if case in ("object", "fist") else 0
    )
    q, human = [], []
    loop = Replay()
    times, positions, speed, good = [], [], [], []
    for k in range(round((9 if case == "clean" else 3.5) / DT)):
        t = k * DT
        frame = None
        if k % 50 == 0:
            hands = [PALM] if 0.4 <= t < 1.1 else []
            if t >= trigger and case != "clean":
                hands = [FIST] if case == "fist" and t == 1.5 else [PALM]
            stamp = t - 0.04
            map_stamp = stamp - 0.5 if case == "old" and t == 1.5 else stamp
            world = (
                blocked if case in ("object", "late") and trigger <= t < 2.4 else table
            )
            if case == "missing" and t == 1.5:
                world = None
            frame = Frame(stamp, fixture(hands), DEPTH, world, stamp, map_stamp)
        q.append(loop.sim.q.copy())
        positions.append(loop.sim.screen()[0].copy())
        speed.append(float(np.max(abs(np.degrees(loop.sim.qd)))))
        alert = None
        if fast and k % 10 == 0 and frame is None:
            captured = round(t - 0.02, 6)
            alert = captured, blocked if onset <= captured < 2.4 else table
        loop.tick(t, frame, button=case == "key" and k == 750, depth_alert=alert)
        c, n = loop.sim.screen()
        times.append(t)
        if loop.person:
            human.append(loop.human.clearance(q[-1]))
        d, e, _ = alignment_error(c, n, loop.person.eye, loop.person.gaze)
        good.append(all(alignment_checks(d, e + loop.drop)))
    p = np.array(positions)
    entry = first_stable_entry(times, good)
    start = next((r[0] for r in loop.events if r[2] == "move"), None)
    event = next(
        (
            r[0]
            for r in loop.events
            if r[0] >= onset and r[1] == "S9" and r[2] == "hold"
        ),
        None,
    )
    stop = next(
        (i for i, t in enumerate(times) if event and t >= event and speed[i] < 0.5),
        None,
    )
    q = np.asarray(q)
    first = round(onset / DT)
    command = round(event / DT) if event else None
    dynamic = case in ("object", "late")

    def gap(a, b):
        return (
            blocked.sample_gap(q[a : b + 1]) * 1000
            if dynamic and b is not None
            else None
        )

    travel = np.linalg.norm(np.diff(p, axis=0), axis=1) * 1000
    return dict(
        case=case,
        fast=fast,
        events=loop.events[:14],
        start=start,
        command=event,
        onset=onset if case != "clean" else None,
        detected=event if dynamic else next((r[0] for r in loop.events if r[5]), None),
        stopped=times[stop] if stop else None,
        peak_speed=max(speed),
        extra_mm=float(travel[first:stop].sum()) if stop else None,
        pre_mm=float(travel[first:command].sum()) if command else None,
        braking_mm=float(travel[command:stop].sum()) if stop else None,
        pre_gap_mm=gap(first, command),
        braking_gap_mm=gap(command, stop),
        person_mm=min(human) * 1000,
        **trajectory(q, p, speed, stop),
        total_mm=float(travel.sum()),
        gap_mm=min(
            table.sample_gap(q),
            blocked.sample_gap(q[first : round(2.4 / DT)]) if dynamic else np.inf,
        )
        * 1000,
        entry_s=float(entry - start) if entry and start else None,
        final=[
            float((p[-1, 0] - loop.person.eye[0]) * 1000),
            float(e),
            float((d - 0.6) * 1000),
        ],
        last_second_mm=float(np.ptp(p[-500:], axis=0).max() * 1000),
        new_move_command=any(
            event is not None and r[0] > event and r[2] == "move" for r in loop.events
        ),
    )


def legacy():
    out = Path("results/review155c")
    run(
        out,
        [
            (0.5, "register"),
            (1.0, "palm"),
            (12.0, "to_recline"),
            (25.0, "to_sit"),
            (38.0, "end"),
        ],
        height_cm=155,
        logs=out,
    )
    with (out / "trace.csv").open(encoding="utf8") as f:
        trace = list(csv.DictReader(f))
    phases = {}
    for a, b in [(24.9, 25), (25, 26.5), (26.5, 27.5), (27.5, 32), (32, 38)]:
        phases[f"{a}-{b}"] = min(
            float(r["dist_m"]) for r in trace if a <= float(r["t"]) < b
        )
    out = Path("results/retreatc")
    run(
        out,
        [
            (0.5, "register"),
            (1.0, "palm"),
            (12.0, "to_recline"),
            (23.0, "palm"),
            (26.0, "end"),
        ],
        height_cm=150,
        logs=out,
    )
    with (out / "trace.csv").open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    return dict(
        recline=phases,
        retreat=[
            {
                k: r[k]
                for k in (
                    "t",
                    "state",
                    "action",
                    "stopped",
                    "q2_deg",
                    "q3_deg",
                    "q4_deg",
                )
            }
            for r in rows
            if 24.8 <= float(r["t"]) <= 25.7
        ],
    )


def main():
    report = dict(servo=compare(), gestures=labelled())
    obs = [
        locate(i / 10, fixture([], 2 * (-1) ** i, i % 5 == 0), DEPTH, BASE)
        for i in range(30)
    ]
    report["eye_sd_mm"] = [
        float(1000 * np.std(x))
        for x in ([raw[0] for _, raw in obs], [p.eye[0] for p, _ in obs])
    ]
    table = estimate(render(OBJECTS))
    blocked = estimate(render([INTRUDER]))
    report["plane"] = table.plane
    report["objects"] = [
        dict(
            low=lo.tolist(),
            high=hi.tolist(),
            center_err_mm=float(np.linalg.norm((lo + hi) / 2 - ref[1]) * 1000),
        )
        for (lo, hi), ref in zip(sorted(table.boxes, key=lambda b: -b[0][0]), OBJECTS)
    ]
    report["runs"] = []
    for case in ("clean", "fist", "key", "object", "old", "missing"):
        row = trial(case, table, blocked)
        print(row, flush=True)
        report["runs"].append(row)
        Path("results/review.json").write_text(json.dumps(report, indent=2))
    second = estimate(render([("box", [0.0, -0.31, 0.22], [0.07, 0.07, 0.215])]))
    report["independent"] = trial("late", table, second)
    report["veto"] = [
        trial("object", table, blocked, True),
        trial("late", table, second, True),
    ]
    report.update(legacy())
    Path("results/review.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
