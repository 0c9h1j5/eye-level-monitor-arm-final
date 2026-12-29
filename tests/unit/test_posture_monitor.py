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


@pytest.mark.parametrize("sample,flag,seconds", [
    (person(z=.101), "posture_changed", 3),
    (person(eye=.051), "head_forward", 10),
    (person(y=.081), "shoulder_forward", 3),
])
def test_single_missing_frame_restarts_timer(sample, flag, seconds):
    monitor = PostureMonitor(person())
    monitor.update(sample, 0)
    hidden = monitor.update(person(visible=False, seen=seconds-.2), seconds-.1)
    assert not hidden.absent and not getattr(hidden, flag)
    assert not getattr(monitor.update(sample, seconds), flag)
    assert not getattr(monitor.update(sample, 2*seconds-.001), flag)
    assert getattr(monitor.update(sample, 2*seconds), flag)


def test_head_and_posture_have_separate_continuous_intervals():
    monitor = PostureMonitor(person())
    head = person(z=.030, eye=.051)
    changed = person(z=.101, eye=.051)
    monitor.update(head, 0)
    assert monitor.update(head, 10).head_forward
    for t, z in [(11, .031), (12, .100)]:
        events = monitor.update(person(z=z, eye=.051), t)
        assert not events.head_forward and not events.posture_changed
    monitor.update(changed, 13)
    assert not monitor.update(changed, 15.999).posture_changed
    events = monitor.update(changed, 16)
    assert events.posture_changed and not events.head_forward
    events = monitor.update(head, 17)
    assert not events.posture_changed and not events.head_forward
    assert not monitor.update(head, 26.999).head_forward
    assert monitor.update(head, 27).head_forward
