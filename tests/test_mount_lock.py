"""VESA 퀵릴리즈 잠금 미확인 시 이동 금지·팝업, 이동 중 신호 상실 시 정지(R-20, D06-5 TR-61~63)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from fsm import LOCK_MSG, LOCK_STOP_MSG, Fsm  # noqa: E402
from interfaces import Observation, PersonState, PostureEvents  # noqa: E402
from safety import lock_state  # noqa: E402


def obs(t, *, palm=False, at_recline=False, changed=False, **kw):
    person = PersonState(True, t, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1.0), (0.2, 0, 1.0), palm, False, False, False)
    base = dict(t=t, person=person, events=PostureEvents(changed, False, False, False), balanced=True, balance="ok",
                link_ok=True, button=False, encoder_fault=False, gap_violation=False, gap_recovered=False,
                plan=None, aligned=False, at_recline=at_recline)
    return Observation(**{**base, **kw})


def in_state(state):
    f = Fsm()
    f.state = state
    return f


def test_lock_state_needs_fresh_closed_reading():
    assert lock_state(True, 1.00, 1.05) == "locked"
    assert lock_state(False, 1.00, 1.05) == "unlocked"
    assert lock_state(True, 1.00, 1.11) == "unknown"        # 0.1 s 넘게 판독 없음 = 신호 상실
    assert lock_state(None, 1.00, 1.01) == "unknown"        # 판독 불가
    assert lock_state(True, None, 1.0) == "unknown"         # 판독 이력 없음


@pytest.mark.parametrize("lock", ["unlocked", "unknown"])
def test_unconfirmed_lock_blocks_move_on_palm_and_pops_up(lock):
    f = in_state("S2")
    c = f.step(obs(1.0, palm=True, mount_lock=lock))
    assert (c.state, c.action, c.message, c.brake_release) == ("S2", "hold", LOCK_MSG, None)   # S3로 안 감, 브레이크 안 풂
    assert f.step(obs(1.1, palm=True, mount_lock=lock)).message == LOCK_MSG                     # 손바닥마다 다시 알림
    assert f.step(obs(1.2, mount_lock=lock)).message is None                                    # 손바닥 없으면 반복 팝업 없음


@pytest.mark.parametrize("lock", ["unlocked", "unknown"])
def test_unconfirmed_lock_blocks_retreat_at_recline(lock):
    c = in_state("S1").step(obs(1.0, palm=True, at_recline=True, mount_lock=lock))
    assert (c.state, c.action, c.brake_release, c.message) == ("S1", "hold", None, LOCK_MSG)


def test_unconfirmed_lock_suppresses_new_proposal_but_locked_resumes():
    f = in_state("S1")
    assert f.step(obs(1.0, changed=True, mount_lock="unlocked")).state == "S1"     # 잠금 모르면 "맞출까요?"도 안 띄움
    assert f.step(obs(2.0, changed=True)).state == "S2"                            # 잠금 확인되면 정상
    assert f.step(obs(3.0, palm=True)).state == "S3"


def test_locked_default_keeps_existing_behavior():
    assert in_state("S2").step(obs(1.0, palm=True)).state == "S3"
    assert in_state("S1").step(obs(1.0, palm=True, at_recline=True)).state == "S10"


@pytest.mark.parametrize("lock", ["unlocked", "unknown"])
def test_signal_lost_while_retreating_stops(lock):
    f = in_state("S1")
    f.step(obs(10.0, palm=True, at_recline=True))
    c = f.step(obs(10.5, mount_lock=lock))
    assert (c.state, c.action, c.message, c.brake_release) == ("S11", "hold", LOCK_STOP_MSG, None)


@pytest.mark.parametrize("lock", ["unlocked", "unknown"])
def test_signal_lost_while_fitting_stops(lock):
    c = in_state("S3").step(obs(5.0, mount_lock=lock))
    assert (c.state, c.action) == ("S11", "hold")


def test_s3_without_lock_problem_is_still_unimplemented():
    with pytest.raises(NotImplementedError):
        in_state("S3").step(obs(5.0))


def test_stop_state_needs_lock_and_new_palm_and_ignores_absence():
    f = in_state("S3")
    f.step(obs(5.0, mount_lock="unknown"))
    assert f.step(obs(6.0, palm=True, mount_lock="unknown")).state == "S11"        # 잠금 그대로면 손바닥으로도 안 풀림
    assert f.step(obs(6.5, mount_lock="locked")).state == "S11"                    # 잠금 돌아와도 손바닥 신호 필요
    assert f.step(obs(7.0, palm=True, mount_lock="locked")).state == "S1"
    assert f.step(obs(8.0, palm=True)).state == "S1"                               # S1에서 곧바로 이동하지 않는다


def test_stop_priority_button_and_link_over_lock():
    assert in_state("S10").step(obs(1.0, button=True, mount_lock="unknown")).state == "S9"
    assert in_state("S10").step(obs(1.0, link_ok=False, mount_lock="unknown")).state == "S6"
    assert in_state("S11").step(obs(1.0, button=True)).state == "S9"


def test_lock_loss_while_idle_does_not_stop_arm():
    c = in_state("S1").step(obs(1.0, mount_lock="unlocked"))
    assert (c.state, c.action, c.message) == ("S1", "hold", LOCK_MSG)              # 자세 유지, 알림 한 번
    assert in_state("S1").step(obs(1.0, mount_lock="locked")).message is None
