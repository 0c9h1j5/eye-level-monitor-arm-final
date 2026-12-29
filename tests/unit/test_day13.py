import numpy as np
import pytest
from eye_level_arm.control import motion, target
from eye_level_arm.safety.safety import normal_goal, interlock_segment_ok, mechanical_ok


def test_day13_look_down():
    eye, gaze = [0,0,1], [0,.8660254,-.5]
    c, r = target.screen_target(eye, gaze, .6)
    assert np.allclose(c, [0,.6,1])
    assert np.allclose(r[:,1], [0,-1,0])
    assert motion.alignment_error(c,r[:,1],eye,gaze) == pytest.approx((.6,0,0))


def test_day13_settings(monkeypatch):
    monkeypatch.setitem(motion.CONFIG["alignment"], "tilt_deg", 0)
    plan = motion.plan_move(np.zeros(6), (0,-.76092,.48415), (0,1,0))
    assert plan.reason or plan.result != "ok"


@pytest.mark.parametrize("sign", [-1,1])
def test_day13_limits(sign):
    a,b = [np.radians([sign*x,0,0,0,0,0]) for x in (120,120.001)]
    assert normal_goal(a) and mechanical_ok(b)
    assert not normal_goal(b) and not interlock_segment_ok(a,b)


def test_day13_fold():
    a,b = [np.radians([0,-35,0,35,x,0]) for x in (0,90)]
    assert normal_goal(a)
    assert not normal_goal(b) and not interlock_segment_ok(a,b)
