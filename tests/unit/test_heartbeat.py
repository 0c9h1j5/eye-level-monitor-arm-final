"""USB 수신이 끊긴 시점부터 보드 시계로 잰다."""
import pytest

from eye_level_arm.io.pc import PCLink
from eye_level_arm.safety.safety import link_alive


@pytest.mark.parametrize("timeout", [0.4, 0.5])
def test_deadline_is_exclusive(timeout):
    assert link_alive(10.0, 10.0 + timeout - 0.001, timeout)
    assert not link_alive(10.0, 10.0 + timeout, timeout)
    assert not link_alive(10.0, 10.0 + timeout + 0.001, timeout)


def test_missing_stale_or_future_signal_is_not_alive():
    assert not link_alive(None, 1)
    assert not link_alive(2, 1)
    assert not link_alive(0, 0.4)
    assert link_alive(0, 0.399)


def test_new_heartbeat_after_disconnect():
    pc = PCLink()
    assert pc.last_heartbeat_s is None
    pc.receive(1.0)
    pc.receive(0.9)
    assert pc.last_heartbeat_s == 1.0
    assert not link_alive(pc.last_heartbeat_s, 1.4)
    pc.receive(1.5)
    assert link_alive(pc.last_heartbeat_s, 1.5)
