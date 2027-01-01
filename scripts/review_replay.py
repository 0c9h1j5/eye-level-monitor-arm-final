"""Replay synchronized RGB, calibrated optical depth and desk depth. Local files only."""

import argparse
import json
from pathlib import Path

import numpy as np

from eye_level_arm.review.depth import estimate
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.review.vision import video
from eye_level_arm.run import CFG, DT


def read_frame(path, stamp, features, shape, source):
    with np.load(path, allow_pickle=False) as s:
        receipt = float(s["receipt"])
        if not np.isfinite(receipt) or not stamp <= receipt <= stamp + 0.5:
            raise ValueError("invalid receipt")
        frame = None
        if s["depth"].shape == shape and abs(float(s["rgb_t"]) - stamp) < 0.005:
            frame = Frame(
                stamp,
                features,
                s["depth"],
                estimate(s["desk"]),
                float(s["depth_t"]),
                float(s["map_t"]),
                s.get("q"),
                float(s.get("encoder_t", np.nan)),
                source,
            )
        return receipt, frame, bool(s["button"]), bool(s["follow_off"])


def read_alerts(paths):
    previous = -1
    for path in paths:
        with np.load(path, allow_pickle=False) as s:
            receipt = float(s["receipt"])
            if not np.isfinite(receipt) or receipt < 0 or receipt <= previous:
                raise ValueError("invalid or unordered alert receipt")
            previous = receipt
            stamp = float(s.get("stamp", np.nan))
            yield receipt, stamp, estimate(s.get("desk"))


def synchronized(
    records, sidecar, source="base", mode="existing", *, standing_frame=None, alerts=()
):
    """Registration consumes a prefix. No command from it reaches the active replay."""
    if standing_frame is not None and standing_frame < 0:
        raise ValueError("negative registration frame")
    loop = Replay(mode=mode)
    k = 0
    trace = []
    brakes = []
    registration = None
    alert_log = []
    stream = iter(read_alerts(alerts))
    pending = next(stream, None)
    last_rgb = -1

    def tick(t, frame=None, button=False, follow_off=False):
        nonlocal pending
        alert = None
        while pending is not None and pending[0] <= t + 1e-9:
            receipt, stamp, world = pending
            # Two arrivals within a servo step cannot override one another.
            alert = (stamp, world) if alert is None else (stamp, None)
            alert_log.append(
                dict(
                    receipt=receipt,
                    t=round(t, 6),
                    stamp=stamp if np.isfinite(stamp) else None,
                )
            )
            pending = next(stream, None)
        before = loop.executor.ramp
        finishing = loop.finishing
        q = loop.sim.q.copy()
        c = loop.sim.screen()[0].copy()
        v = float(np.max(abs(np.degrees(loop.sim.qd))))
        action = loop.tick(t, frame, button, follow_off, depth_alert=alert)
        if alert is not None:
            alert_log[-1]["veto"] = loop.reason == "depth_veto"
        if before is None and loop.executor.ramp is not None:
            events, _, _, _, closing = loop.posture
            cause = (
                loop.reason
                if not loop.valid
                else "button"
                if button
                else "fist"
                if loop.events[-1][5]
                else "head"
                if events.head_forward
                else "shoulder"
                if events.shoulder_forward
                else "approach"
                if closing
                else action
            )
            brakes.append(
                dict(
                    cause=cause,
                    command=round(t, 6),
                    speed_deg_s=v,
                    finishing=bool(finishing),
                    warning=bool(loop.last_command.warning_sound),
                    state=loop.last_command.state,
                    initial_q_deg=np.degrees(q).tolist(),
                    initial_center_mm=(c * 1000).tolist(),
                    start=len(trace),
                )
            )
        trace.append(
            (
                round(t + DT, 6),
                action,
                loop.sim.screen()[0].copy(),
                float(np.max(abs(np.degrees(loop.sim.qd)))),
                loop.sim.q.copy(),
                loop.finishing,
            )
        )

    for index, (stamp, features, shape) in enumerate(records):
        if not np.isfinite(stamp) or stamp <= last_rgb:
            raise ValueError("invalid RGB order")
        last_rgb = stamp
        path = sidecar / f"{index:06d}.npz"
        try:
            receipt, frame, button, follow_off = read_frame(
                path, stamp, features, shape, source
            )
            if receipt < (k - 1) * DT:
                raise ValueError("order")
        except (OSError, ValueError, TypeError, KeyError, IndexError):
            receipt, frame, button, follow_off = max(stamp, k * DT), None, True, False
        while k * DT + 1e-9 < receipt:
            tick(k * DT)
            k += 1
        if standing_frame is not None and index <= standing_frame:
            if index == standing_frame:
                probe = Replay()
                if frame is None or button or follow_off:
                    raise ValueError("missing registration")
                probe.ingest(k * DT, frame, False)
                if not probe.valid:
                    raise ValueError("invalid registration: " + probe.reason)
                loop = Replay(mode=mode, standing=(probe.person.eye, probe.person.gaze))
                loop.last = probe.last
                registration = dict(frame=index, capture=stamp, receipt=receipt)
            tick(k * DT)
        else:
            tick(k * DT, frame, button or frame is None, follow_off)
        k += 1
    if standing_frame is not None and registration is None:
        raise ValueError("registration frame not found")
    for _ in range(round(1.5 / DT)):
        tick(k * DT, button=True)
        k += 1
    for brake in brakes:
        start = brake.pop("start")
        end = next(
            (
                i
                for i in range(start, len(trace))
                if trace[i][3] < CFG["motion"]["stopped_deg_s"]
            ),
            None,
        )
        brake.update(stopped=None, travel_mm=None, joint_delta_deg=None)
        if end is not None:
            centers = [brake["initial_center_mm"]] + [
                x[2] * 1000 for x in trace[start : end + 1]
            ]
            brake.update(
                stopped=trace[end][0],
                travel_mm=float(np.linalg.norm(np.diff(centers, axis=0), axis=1).sum()),
                joint_delta_deg=float(
                    np.max(abs(np.degrees(trace[end][4]) - brake["initial_q_deg"]))
                ),
            )
    motion = [
        dict(
            t=t,
            action=action,
            center_mm=(center * 1000).round(4).tolist(),
            peak_deg_s=round(speed, 5),
            q_deg=np.degrees(q).round(6).tolist(),
            finishing=bool(finishing),
        )
        for t, action, center, speed, q, finishing in trace
        if t == DT or round(t / DT) % 5 == 0
    ]
    return dict(
        events=loop.events,
        registration=registration,
        plans=loop.requests,
        alerts=alert_log,
        brakes=brakes,
        stop_command=brakes[0]["command"] if brakes else None,
        stopped=brakes[0]["stopped"] if brakes else None,
        motion=motion,
        q_deg=np.degrees(loop.sim.q).tolist(),
        speed_deg_s=np.degrees(loop.sim.qd).tolist(),
        reason=loop.reason,
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file", type=Path)
    ap.add_argument("sidecar", type=Path)
    ap.add_argument("--source", choices=("base", "screen"), default="base")
    ap.add_argument(
        "--mode", choices=("existing", "P", "PD", "PID"), default="existing"
    )
    ap.add_argument("--tiled", action="store_true")
    ap.add_argument("--standing-frame", type=int)
    ap.add_argument(
        "--alerts", type=Path, help="directory of receipt-ordered depth NPZ files"
    )
    a = ap.parse_args()
    alerts = sorted(a.alerts.glob("*.npz")) if a.alerts else []
    if a.alerts and not alerts:
        ap.error("empty alert directory")
    print(
        json.dumps(
            synchronized(
                video(a.file, tiled=a.tiled),
                a.sidecar,
                a.source,
                a.mode,
                standing_frame=a.standing_frame,
                alerts=alerts,
            ),
            allow_nan=False,
        )
    )
