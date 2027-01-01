"""Counterexamples found in the independent review."""

import numpy as np
import pytest

from eye_level_arm.interfaces import Command
from eye_level_arm.review import loop
from eye_level_arm.review.depth import Map
from eye_level_arm.review.vision import Features


def sample(t=0):
    uv = np.array(
        [
            [312, 131],
            [327, 131],
            [312, 131],
            [327, 131],
            [275, 184],
            [364, 184],
            [320, 143],
        ]
    )
    return loop.Frame(
        t, Features([], uv), np.full((360, 640), 0.78), Map(0.0055, []), t, t
    )


@pytest.mark.parametrize(
    "cause", ["head_forward", "shoulder_forward", "closing", "warning", "done"]
)
def test_cancel_tail(monkeypatch, cause):
    arm = loop.Replay()
    arm.tick(0, sample())
    arm.started = arm.finishing = True
    monkeypatch.setattr(arm.executor, "running", lambda t: cause != "done")
    monkeypatch.setattr(arm.executor, "stop", lambda t: None)
    events, moving, held, direction, _ = arm.posture
    if cause.endswith("forward"):
        setattr(events, cause, True)
    arm.posture = events, moving, held, direction, cause == "closing"
    monkeypatch.setattr(
        arm.fsm,
        "step",
        lambda obs: Command("S1", "hold", warning_sound=cause == "warning"),
    )
    arm.tick(0.002)
    assert not arm.finishing and not arm.started


def test_no_assumed_standing():
    arm = loop.Replay()
    arm.tick(0, sample())
    assert arm.tracking.stored is None


def test_use_registered_target(monkeypatch):
    arm = loop.Replay()
    arm.tick(0, sample())
    target = ((0.0, -0.81, 0.92), (0.0, 1.0, 0.0))
    arm.tracking.stored = target
    monkeypatch.setattr(
        arm.fsm, "step", lambda obs: Command("S3", "plan", target="stored")
    )

    def check(q, eye, gaze, *args):
        assert (eye, gaze) == target
        raise LookupError

    monkeypatch.setattr(loop, "plan_move", check)
    with pytest.raises(LookupError):
        arm.tick(0.002)


def test_transition_reference(monkeypatch):
    arm = loop.Replay()
    arm.tick(0, sample())
    arm.tracking.monitor.reference = (1, 1, 1)
    arm.posture[0].posture_changed = True
    arm.plan = object()
    monkeypatch.setattr(
        arm.fsm, "step", lambda obs: Command("S1", "hold", finish_move=True)
    )
    arm.tick(0.002)
    assert arm.tracking.monitor.reference != (1, 1, 1)
    assert not arm.posture[0].posture_changed
    assert not arm.finishing


def test_ambiguous_and_transition():
    from eye_level_arm.review.vision import Hand, Signals

    loose = Hand("None", 0.8, 0, False)
    s = Signals()
    assert not s.update(0, [loose], True)[1]
    assert s.update(0.1, [loose], True)[1]
    assert s.update(0.2, [Hand("Closed_Fist", 0.8, 0, False)], True)[1]
    s.update(0.3, [Hand("Open_Palm", 0.8, 4)], True)
    assert s.update(0.4, [loose], True)[1]


def test_audit_hold(monkeypatch):
    from pathlib import Path

    monkeypatch.syspath_prepend(str(Path(__file__).parents[2] / "scripts"))
    from review_trials import trajectory
    from review_verify import clearance

    assert clearance(0, 40) == "indeterminate"
    assert clearance(None, 40) == "unmeasured"
    assert clearance(49, 50) == "below_margin"
    assert clearance(50, 50) == "margin_met"
    q, p, v = np.zeros((501, 6)), np.zeros((501, 3)), np.zeros(501)
    assert trajectory(q, p, v, 499)["restarted"] is None
    q[5:, 1] = 0.00001
    p[5:, 0] = 0.0001
    drift = trajectory(q, p, v, 0)
    assert drift["drift_deg"] > 0 and drift["drift_mm"] > 0
    v[400] = 1.0
    assert trajectory(q, p, v, 0)["restarted"]


def test_approaching_during_finish_stops_real_route():
    from eye_level_arm.review.vision import Hand
    from eye_level_arm.run import DT

    arm = loop.Replay()
    for k in range(751):
        t = k * DT
        f = sample(t) if k % 50 == 0 else None
        if f and 0.4 <= t < 1.1:
            f.rgb.hands = [Hand("Open_Palm", 0.91, 4)]
        arm.tick(t, f)
    assert arm.executor.running(t)
    arm.finishing = True
    arm.fsm.state = "S1"
    f = sample(t + DT)
    f.registered_depth[:] = 0.74
    assert arm.tick(t + DT, f) == "hold"
    assert not arm.finishing and arm.executor.ramp is not None


def test_person_envelope_blocks(monkeypatch):
    from dataclasses import replace

    arm = loop.Replay()
    f = sample()
    p, raw = loop.locate(0, f.rgb, f.registered_depth, loop.BASE)
    c = arm.sim.screen()[0]
    close = replace(p, eye=tuple(c))
    monkeypatch.setattr(loop, "locate", lambda *args: (close, raw))
    arm.ingest(0, f, False)
    assert not arm.valid and arm.human_gap < 0.05


def test_depth_veto_cannot_authorize():
    arm = loop.Replay()
    arm.tick(0, sample())
    arm.tick(0.04, depth_alert=(0.02, None))
    assert not arm.valid
    arm.tick(0.06, depth_alert=(0.04, Map(0.0055, [])))
    assert not arm.valid and not arm.started


def test_no_immediate_follow_without_standing_registration():
    arm = loop.Replay()
    arm.tick(0, sample())
    f = sample(0.1)
    f.rgb.uv[:, 1] -= 80
    arm.tick(0.1, f)
    assert arm.posture[1] and arm.posture[3] is None
    assert not arm.started


def test_reapproval_moves_encoders_and_panel():
    from eye_level_arm.review.vision import Hand
    from eye_level_arm.run import DT

    arm = loop.Replay()
    palm = Hand("Open_Palm", 0.95, 4)
    for k in range(2101):
        t = k * DT
        f = sample(t) if k % 50 == 0 else None
        if f and t >= 0.4:
            f.rgb.hands = [palm]
            if k == 750:
                f.rgb.hands = [Hand("Closed_Fist", 0.95, 0)]
            if 2.5 <= t < 3:
                f.rgb.hands = [Hand("Victory", 0.9, 2)]
        arm.tick(t, f)
        if k == 1250:
            q = arm.sim.q.copy()
            c = arm.sim.screen()[0].copy()
        if k == 1649:
            assert np.max(abs(np.degrees(arm.sim.q - q))) < 0.01
            assert np.linalg.norm(arm.sim.screen()[0] - c) < 0.0001
    assert np.max(abs(np.degrees(arm.sim.q - q))) > 1
    assert np.linalg.norm(arm.sim.screen()[0] - c) > 0.001


def test_new_pose_has_one_plan():
    from eye_level_arm.review.vision import Hand
    from eye_level_arm.run import DT

    arm = loop.Replay()
    for k in range(9001):
        t = k * DT
        f = sample(t) if k % 50 == 0 else None
        if f and 0.4 <= t < 1.1:
            f.rgb.hands = [Hand("Open_Palm", 0.91, 4)]
        if f and t >= 7:
            f.rgb.uv[:, 1] -= 40
        arm.tick(t, f)
    plans = [r[0] for r in arm.events if r[2] == "plan"]
    assert len(plans) == 2 and plans[1] >= 8, arm.events
    assert not arm.finishing and not arm.started and not arm.posture[0].posture_changed
