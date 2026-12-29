import math
import numpy as np
import pytest
from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import plan_descent, plan_move
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.run import REST, StopTorqueModel, descent_segment_ok, segment_ok


def back(q):
    return plan_descent(q, REST, descent_segment_ok, StopTorqueModel().ratio)


def test_no_return_from_torso_overlap():
    q = np.radians([13.8,15,-15,-10,60,30])
    assert back(q).result != "ok"
    assert not Fsm()._return_ok(tuple(q))


def test_clear_torso_before_rotating():
    q = np.radians([7.1,15,-25,20,93,-60])
    p = back(q)
    assert p.result == "ok" and sum(p.durations_s)<=30
    assert p.waypoints[0][1] < q[1] and p.waypoints[0][4:] == tuple(q[4:])


@pytest.mark.parametrize("j5",[-29.999,-30.001,-29.9999])
def test_no_unsafe_fallback(j5):
    q = np.radians([-13.9,15,0,-5,j5,-30])
    p = back(q)
    if j5 == -29.999:
        assert p.result == "ok"
    if p.result == "ok":
        assert math.degrees(p.waypoints[-2][1]) == pytest.approx(18.)
    else:
        assert not Fsm()._return_ok(tuple(q))


@pytest.mark.parametrize("sign",[-1,1])
def test_near_portrait(sign):
    p = back(np.radians([0,-6,-42.5,48,.001,sign*92]))
    assert p.result == "ok" and sum(p.durations_s)<=30


@pytest.mark.parametrize("y,z,maximum",[(-1.05,.85,50),(-1.10,.96,125.41),(-.65,.70,50)])
def test_eye_boundaries(y,z,maximum):
    q = np.radians([0,19,-20,34,0,0])
    p = plan_move(q,(0,y,z),(0,1,0),segment_ok,StopTorqueModel().ratio)
    assert p.result=="ok" and 50<=p.drop_mm<=maximum
    a,b,t = panel(p.q_goal)
    assert .5<=math.hypot(a-y,b-z)<=.7 and abs((b-z)*1000+p.drop_mm)<=30
    assert abs(math.degrees(t))<=10 and sum(p.durations_s)<=6
    assert back(p.q_goal).result=="ok"


def test_mug_gap_also_applies_with_wrist_at_zero():
    q = np.radians([-13.9,15,0,-5,0,0])
    assert back(q).result != "ok"
    assert not Fsm()._return_ok(tuple(q))


def test_nominal_decimal_returns_are_explicitly_checked():
    from eye_level_arm.control.motion import rechecked_returns, verified_returns
    model = StopTorqueModel()
    missing = []
    changed = 0
    for q in verified_returns():
        v = list(q)
        v[4] += math.radians(-.001 if v[4] > 0 else .001)
        decimal = tuple(np.radians(np.round(np.degrees(v), 3)))
        changed += decimal != tuple(v)
        if plan_descent(decimal, REST, descent_segment_ok, model.ratio).result != "ok":
            missing.append(decimal)
        other = list(decimal)
        other[4] = np.nextafter(other[4], np.inf)
        if tuple(other) not in rechecked_returns():
            assert plan_descent(other, REST, descent_segment_ok, model.ratio).result != "ok"
    assert len(verified_returns()) == 48 and changed == 20
    assert len(missing) == 0
