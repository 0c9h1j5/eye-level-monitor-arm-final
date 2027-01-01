"""First 2 s of held-out RGB, hypothetical 45 degree vertical field and 780 mm plane."""

import json
from dataclasses import replace

import numpy as np
from review_rgb import get, root, v
from review_trials import DEPTH, PALM

from eye_level_arm.control.target import screen_target
from eye_level_arm.review.depth import estimate, render
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.run import DT, alignment_error


def run():
    rows = []
    chosen = None
    for t, ft, (h, w) in v.video(get("abc")):
        if t >= 2:
            break
        row = dict(t=t, features=ft.uv is not None, located=False, target=False)
        rows.append(row)
        if ft.uv is None:
            continue
        scale = 180 * 2 * np.tan(np.radians(22.5)) / h
        uv = (ft.uv - [(w - 1) / 2, (h - 1) / 2]) * scale + [319.5, 179.5]
        shifted = replace(ft, uv=uv, hands=[])
        obs = v.locate(t, shifted, DEPTH, v.BASE)
        if obs:
            person, _ = obs
            row["located"] = True
            center, _ = screen_target(person.eye, person.gaze, 0.60)
            row["target"] = bool(np.isfinite(center).all())
            if chosen is None:
                chosen = (t, shifted, person, center)
    result = dict(rows=rows)
    if chosen:
        t0, ft, person, center = chosen
        loop = Replay()
        table = estimate(render([]))
        for k in range(4501):
            t = k * DT
            frame = None
            if k % 50 == 0:
                x = replace(ft, hands=[PALM] if 0.4 <= t < 1.1 else [])
                frame = Frame(t - 0.04, x, DEPTH, table, t - 0.04, t - 0.04)
            loop.tick(t, frame)
        c, n = loop.sim.screen()
        result.update(
            selected=t0,
            events=loop.events[:12],
            requests=loop.requests,
            alignment=alignment_error(c, n, person.eye, person.gaze),
            actual_minus_nominal_mm=((c - center) * 1000).tolist(),
            actual=c.tolist(),
        )
    print(result)
    (root / "mixed.json").write_text(json.dumps(result, default=float))


if __name__ == "__main__":
    run()
