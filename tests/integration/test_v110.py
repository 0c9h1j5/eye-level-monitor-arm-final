from dataclasses import replace

import numpy as np
import pytest

from eye_level_arm.review.depth import Map, estimate, render
from eye_level_arm.review.loop import Frame, Replay
from eye_level_arm.review.servo import Servo, compare
from eye_level_arm.review.vision import BASE, Features, Hand, Mount, Signals, locate
from eye_level_arm.run import DT, REST

PALM = Hand("Open_Palm", 0.9, 4)
FIST = Hand("Closed_Fist", 0.6, 0)
PIXELS = np.array(
    [[312, 131], [327, 131], [312, 131], [327, 131], [275, 184], [364, 184], [320, 143]], float
)
Z = np.full((360, 640), 0.78)
TABLE = Map(0.0055, [])


def frame(t, hands=()):
    return Frame(t, Features(hands, PIXELS), Z, TABLE, t, t)


def test_approval_release():
    s = Signals()
    rows = [s.update(i / 10, [] if i < 4 else [PALM], True)[0] for i in range(25)]
    assert sum(rows) == 1
    assert s.update(2.5, [PALM, FIST], True) == (False, True)
    for i in range(26, 36):
        assert not s.update(i / 10, [PALM], True)[0]


def test_no_first_registration_or_depth():
    loop = Replay()
    for k in range(600):
        t = k * DT
        f = replace(frame(t, [PALM]), registered_depth=None) if k % 50 == 0 else None
        assert loop.tick(t, f) == "hold"
    assert loop.person is None
    np.testing.assert_allclose(loop.sim.q, REST, atol=1e-7)


def test_webcam_mount_and_clock():
    m = Mount()
    lens = m.screen(np.zeros(6))
    c, n = m.arm.screen()
    np.testing.assert_allclose(lens.origin - c, [0, -0.0026, 0.1915], atol=1e-8)
    assert np.degrees(np.arccos(n @ lens.axes[:, 2])) == pytest.approx(18)
    p = BASE.world([200, 150], 0.8, Z.shape)
    np.testing.assert_allclose(lens.origin + lens.axes @ lens.local(p), p)
    loop = Replay()
    f = replace(frame(0.1), source="screen", capture_q=REST, encoder_t=0.05)
    loop.tick(0.12, f)
    assert loop.person is None


def test_eye_shift_and_blink():
    f = frame(0).rgb
    shifted = PIXELS.copy()
    shifted[:2] += 2
    person, raw = locate(0, f, Z, BASE)
    other, moved = locate(0.1, Features([], shifted), Z, BASE)
    blink, _ = locate(0.2, Features([], shifted, True), Z, BASE)
    assert np.linalg.norm(moved - raw) > 5 * np.linalg.norm(np.subtract(person.eye, other.eye))
    np.testing.assert_allclose(person.eye, blink.eye)


def test_virtual_depth():
    z = render([("box", [0.1, -0.28, 0.0555], [0.08, 0.05, 0.05])])
    m = estimate(z)
    assert m.plane == pytest.approx(0.0055, abs=0.002)
    assert len(m.boxes) == 1
    np.testing.assert_allclose(np.mean(m.boxes[0], axis=0), [0.1, -0.28, 0.0555], atol=0.012)
    z[120, 160] = np.nan
    assert estimate(z) is None and estimate(np.zeros_like(z)) is None


@pytest.mark.parametrize(
    "fault", ["fist", "timeout", "stale", "repeat", "button", "object", "missing", "two"]
)
def test_never_resume_on_held_signal(fault):
    loop = Replay()
    for k in range(1700):
        t = k * DT
        f = frame(t, [] if t < 0.4 else [PALM]) if k % 50 == 0 else None
        if k == 750:
            f = dict(
                fist=frame(t, [FIST]),
                timeout=None,
                stale=replace(f, map_t=t - 0.4),
                repeat=frame(t - 0.1, [PALM]),
                button=f,
                object=replace(
                    f, occupancy=Map(0, [(np.array([-0.4, -0.6, 0]), np.array([0.4, 0.1, 0.9]))])
                ),
                missing=replace(f, occupancy=None),
                two=frame(t, [PALM, FIST]),
            )[fault]
        action = loop.tick(t, f, button=k == 750 and fault == "button")
        if k == 700:
            assert action == "move", loop.events
        if k >= 800:
            assert action == "hold", loop.events
    assert max(abs(np.degrees(loop.sim.qd))) < 0.5
    assert loop.fsm.guard_trips == 0


def test_antiwindup():
    servo = Servo(REST, "PID")
    servo.step(REST + 10)
    np.testing.assert_equal(servo.integral, 0)
    servo.step(REST, hold=True)
    np.testing.assert_equal(servo.integral, 0)
    rows = compare()
    assert len(rows) == 8
    for r in rows:
        assert all(np.asarray(r["peak_nm"]) <= servo.limit + 1e-8)


def test_occlusion_is_not_a_release():
    s = Signals()
    approvals = []
    for i in range(40):
        hands = [] if i < 4 or 10 <= i < 20 else [PALM]
        if 26 <= i < 30:
            hands = [Hand("Victory", 0.88, 2)]
        if s.update(i / 10, hands, True)[0]:
            approvals.append(i)
    assert approvals == [7, 33]


def test_moderate_confidence_needs_longer_and_folded_unknown_stops():
    s = Signals()
    hand = Hand("Open_Palm", 0.58, 4)
    events = [s.update(i / 10, [] if i < 3 else [hand], True)[0] for i in range(15)]
    assert [i for i, e in enumerate(events) if e] == [10]
    assert s.update(1.5, [Hand("None", 0.59, 0)], True) == (False, True)


def test_reapproval_requires_neutral_after_stop():
    loop = Replay()
    for k in range(2100):
        t = k * DT
        hands = [] if t < 0.4 else [PALM]
        if t == 1.5:
            hands = [FIST]
        if 2.5 <= t < 3:
            hands = [Hand("Victory", 0.9, 2)]
        loop.tick(t, frame(t, hands) if k % 50 == 0 else None)
    starts = [t for t, _, action, *_ in loop.events if action == "move"]
    assert len(starts) == 2 and starts[1] >= 3.3, loop.events
    assert loop.fsm.guard_trips == 0


def test_aged_encoder_and_rgb():
    loop = Replay()
    loop.tick(0.5, replace(frame(0.4), depth_t=0.35))
    assert loop.person is None
    loop.tick(0.6, replace(frame(0.6), map_t=0.7))
    assert loop.person is None
    loop.tick(0.7, replace(frame(0.7), source="screen", capture_q=np.full(6, np.nan), encoder_t=0.7))
    assert loop.person is None


def test_exterior_forward_kinematics():
    from eye_level_arm.io.sim import ArmSim
    from eye_level_arm.review.depth import BOUNDS, moving_boxes

    q = np.radians([13, -25, 5, 12, 0, 0])
    arm = ArmSim(q)
    for i, (origin, rotation, _) in enumerate(moving_boxes([q])):
        body = arm.data.body(f"link{i + 1}")
        r = body.xmat.reshape(3, 3)
        np.testing.assert_allclose(rotation[0], r, atol=1e-10)
        np.testing.assert_allclose(origin[0], body.xpos + r @ BOUNDS[i].mean(0), atol=1e-10)
