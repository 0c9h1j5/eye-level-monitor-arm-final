"""D04 U-02. +y는 화면 쪽, 기준은 등록한 앉기."""
import pytest

from eye_level_arm.interfaces import PersonState
from eye_level_arm.perception.posture import PostureMonitor


def person(y=0., z=0., eye=0., visible=True, seen=0.):
    return PersonState(visible, seen, (0, eye, .2), (0, 1, 0),
                       (-.2, y, z), (.2, y, z), False, False, False)


@pytest.mark.parametrize("y,z,changed,lean", [
    (-.08, 0, False, False), (-.081, 0, True, False),
    (0, .1, False, False), (0, -.101, True, False),
    (.081, 0, False, True), (.081, .151, True, False)])
def test_change(y, z, changed, lean):
    monitor = PostureMonitor(person())
    p = person(y, z)
    monitor.update(p, 0)
    monitor.update(person(), 2)
    monitor.update(p, 3)
    assert not monitor.update(p, 5.999).posture_changed
    events = monitor.update(p, 6)
    assert events.posture_changed is changed
    assert events.shoulder_forward is lean


@pytest.mark.parametrize("y,eye,expected", [(.03,.051,True), (.031,.06,False), (0,.05,False)])
def test_head_and_absence(y, eye, expected):
    monitor = PostureMonitor(person())
    p = person(y, eye=eye)
    monitor.update(p, 0)
    assert not monitor.update(person(visible=False, seen=1), 2).absent
    assert monitor.update(person(visible=False, seen=1), 2.001).absent
    monitor.update(p, 3)
    assert not monitor.update(p, 12.999).head_forward
    assert monitor.update(p, 13).head_forward is expected


def test_suppress_and_arrival():
    monitor = PostureMonitor(person())
    monitor.suppress(person(-.2))
    assert not monitor.update(person(-.23), 4).posture_changed
    monitor.update(person(-.231), 5)
    assert monitor.update(person(-.231), 8).posture_changed
    monitor.suppress(person(-.231))
    monitor.set_reference(person(-.231))
    assert not monitor.update(person(-.231), 12).posture_changed
    monitor.update(person(), 13)
    assert monitor.update(person(), 16).posture_changed
