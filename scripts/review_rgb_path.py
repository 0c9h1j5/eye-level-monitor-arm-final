"""Windows-only supplementary replay. Eye-only fixture or recorded hand features with synthetic eye and depth."""

import json

import numpy as np
from review_rgb import root, v
from review_trials import DEPTH, PALM, fixture

from eye_level_arm.control.target import screen_target
from eye_level_arm.review.depth import estimate, render
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.run import CFG, DT, alignment_error


def path(hands=None):
    table = estimate(render([]))
    assert table
    loop = Replay()
    seq = []
    i = 0
    for k in range(4501 if hands is None else int((hands[-1][0] + 0.05) / DT)):
        t = k * DT
        frame = None
        if hands is None and k % 50 == 0:
            frame = Frame(
                t - 0.04,
                fixture([PALM] if 0.4 <= t < 1.1 else []),
                DEPTH,
                table,
                t - 0.04,
                t - 0.04,
            )
        elif hands is not None and i < len(hands) and t + 1e-9 >= hands[i][0] + 0.04:
            ts, signal = hands[i]
            frame = Frame(ts, fixture(signal), DEPTH, table, ts, ts)
            i += 1
        c, n = loop.sim.screen()
        seq.append([t, max(abs(np.degrees(loop.sim.qd))), *c])
        loop.tick(t, frame)
        if hands is not None and t > hands[-1][0] + 0.04:
            break
    seq = np.array(seq)
    event = next((t for t, state, action, *_ in loop.events if state == "S9"), None)
    info = dict(
        events=loop.events[:20],
        requests=loop.requests,
        last=t,
        peak=float(seq[:, 1].max()),
    )
    if event is not None:
        stop = seq[(seq[:, 0] >= event) & (seq[:, 1] < 0.5)]
        if len(stop):
            info.update(
                stop=float(stop[0, 0]),
                speed_at_request=float(seq[round(event / DT), 1]),
                after_mm=float(
                    1000
                    * np.linalg.norm(
                        np.diff(
                            seq[round(event / DT) : round(stop[0, 0] / DT) + 1, 2:],
                            axis=0,
                        ),
                        axis=1,
                    ).sum()
                ),
            )
    if hands is None:
        person, raw = v.locate(0, fixture([]), DEPTH, v.BASE)
        target, _ = screen_target(person.eye, person.gaze, 0.6)
        goal = v.ArmSim(np.radians(loop.requests[0]["goal_deg"])).screen()[0]
        info.update(
            eye=list(person.eye),
            raw=list(raw),
            gaze=list(person.gaze),
            nominal=target.tolist(),
            planned=goal.tolist(),
            actual=c.tolist(),
            actual_minus_nominal_mm=((c - target) * 1000).tolist(),
            actual_minus_planned_mm=((c - goal) * 1000).tolist(),
            alignment=alignment_error(c, n, person.eye, person.gaze),
            distances=CFG["alignment"]["distances_m"],
        )
    return info


if __name__ == "__main__":
    result = path()
    print(result)
    (root / "eye.json").write_text(json.dumps(result, default=float))
