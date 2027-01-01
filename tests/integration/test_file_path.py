"""Sensor-side fixtures. Never set the controller state or substitute its stop method."""

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from eye_level_arm.review.vision import Features, Hand

root = Path(__file__).parents[2]
spec = importlib.util.spec_from_file_location(
    "review_replay", root / "scripts/review_replay.py"
)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def records(folder, case):
    from eye_level_arm.review.depth import render

    desk = render([])
    until = {
        "head": 125,
        "shoulder": 53,
        "approach": 40,
        "rise": 126,
        "forward_rise": 96,
        "tail": 85,
        "lean_tail": 82,
    }.get(case, 35)
    for i in range(until):
        t = i / 10
        uv = np.array(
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
        depth = np.full((360, 640), 0.78, dtype=np.float32)
        palm = 75 if case == "head" else 4
        hands = [Hand("Open_Palm", 0.95, 4)] if palm <= i < palm + 6 else []
        if case == "head" and i >= 3:
            depth[:160] = 0.71
        if case == "shoulder" and i >= 3:
            depth[165:] = 0.68
        if case == "approach" and i >= 16:
            depth[:] = 0.75
        if case == "tail" and i >= 55:
            depth[:] = 0.75
        if case == "lean_tail":
            depth[165:] = 0.78 - min(i, 31) * 0.0028
            hands = [Hand("Open_Palm", 0.95, 4)] if 9 <= i < 15 else []
        if case == "forward_rise" and (i == 0 or i >= 70):
            uv[:, 1] -= 80
        if case == "rise" and (i == 0 or i >= 70):
            uv[:, 1] -= 68
            depth[:] = 0.89
        np.savez_compressed(
            folder / f"{i:06d}.npz",
            depth=depth,
            desk=desk,
            rgb_t=t,
            depth_t=t,
            map_t=t,
            receipt=t + 0.04,
            button=False,
            follow_off=False,
        )
        yield t, Features(hands, uv), depth.shape


@pytest.mark.parametrize("case", ["head", "shoulder", "approach"])
def test_natural_stop(tmp_path, case):
    r = module.synchronized(records(tmp_path, case), tmp_path)
    assert r["stop_command"] is not None, r["events"]
    stop = r["brakes"][0]
    assert stop["cause"] == case and stop["speed_deg_s"] > 0.5
    assert stop["warning"] == (case == "shoulder")
    assert stop["command"] < stop["stopped"] <= stop["command"] + 1
    assert stop["travel_mm"] > 0 and stop["joint_delta_deg"] > 0
    assert max(abs(np.array(r["speed_deg_s"]))) < 0.5


def test_standing_motion(tmp_path):
    r = module.synchronized(records(tmp_path, "rise"), tmp_path, standing_frame=0)
    assert "stored" in [plan["target"] for plan in r["plans"]], r["events"]


def test_early_alert(tmp_path):
    from eye_level_arm.review.depth import render

    path = tmp_path / "alert.npz"
    np.savez(
        path,
        stamp=1.46,
        receipt=1.48,
        desk=render([("box", [0, -0.19, 0.22], [0.07, 0.07, 0.215])]),
    )
    r = module.synchronized(records(tmp_path, "depth"), tmp_path, alerts=[path])
    assert r["stop_command"] == 1.48 and r["brakes"][0]["cause"] == "depth_veto"


@pytest.mark.parametrize("case", ["tail", "lean_tail"])
def test_natural_finish_brake(case, tmp_path):
    r = module.synchronized(records(tmp_path, case), tmp_path)
    b = r["brakes"][0]
    json.dumps(r, allow_nan=False)
    assert b["finishing"] and b["state"] == "S1", (r["events"], b)
    assert b["cause"] == ("approach" if case == "tail" else "shoulder")
    assert b["warning"] == (case == "lean_tail")
    assert b["speed_deg_s"] > 0.5 and 0 < b["stopped"] - b["command"] < 1
    assert b["travel_mm"] > 0 and b["joint_delta_deg"] > 0
    # A fresh follow plan is allowed only after one second in the new posture.
    until = b["command"] + 1
    assert not any(
        m["finishing"] for m in r["motion"] if b["command"] < m["t"] <= until
    )
    assert all(p["t"] >= until for p in r["plans"][1:])
    assert (
        max(m["peak_deg_s"] for m in r["motion"] if b["stopped"] < m["t"] < until) < 0.5
    )


def test_forward_rise_waits(tmp_path):
    r = module.synchronized(
        records(tmp_path, "forward_rise"), tmp_path, standing_frame=0
    )
    assert r["plans"][1]["target"] == "measured" and r["plans"][1]["t"] >= 8.04


@pytest.mark.parametrize("error", ["missing", "stale", "absent"])
def test_bad_registration(tmp_path, error):
    def source():
        for i, (t, f, shape) in enumerate(records(tmp_path, "rise")):
            path = tmp_path / "000000.npz"
            if error == "missing":
                path.unlink()
            if error == "absent":
                f.uv = None
            if error == "stale":
                with np.load(path) as a:
                    data = dict(a)
                data["depth_t"] = -0.4
                np.savez(path, **data)
            yield t, f, shape
            break

    with pytest.raises(ValueError, match="registration"):
        module.synchronized(source(), tmp_path, standing_frame=0)


@pytest.mark.parametrize(
    "fault", ["empty", "stale", "replayed", "future", "no_observation", "old_depth"]
)
def test_file_veto_cannot_resume(tmp_path, fault):
    from eye_level_arm.review.depth import render

    paths = []
    if fault not in ("no_observation", "old_depth"):
        desk = render([])
        if fault == "replayed":
            paths.append(tmp_path / "first.npz")
            np.savez(paths[-1], stamp=1.46, receipt=1.47, desk=desk)
        paths.append(tmp_path / "bad.npz")
        np.savez(
            paths[-1],
            stamp={"stale": 1.2, "future": 1.50}.get(fault, 1.46),
            receipt=1.48,
            desk=np.zeros_like(desk) if fault == "empty" else desk,
        )

    def source():
        for i, (t, f, shape) in enumerate(records(tmp_path, "depth")):
            if i == 15 and fault == "no_observation":
                f.uv = None
            if i == 15 and fault == "old_depth":
                path = tmp_path / f"{i:06d}.npz"
                with np.load(path) as values:
                    data = dict(values)
                data["depth_t"] = t - 0.5
                np.savez(path, **data)
            if i >= 16:
                f.hands = [Hand("Open_Palm", 0.95, 4)]
            yield t, f, shape

    r = module.synchronized(source(), tmp_path, alerts=paths)
    assert r["stop_command"] == (1.48 if paths else 1.54)
    assert len(r["plans"]) == 1 and r["stopped"] < 2.1
    assert max(m["peak_deg_s"] for m in r["motion"] if m["t"] > 2.1) < 0.5
