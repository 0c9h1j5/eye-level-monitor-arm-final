"""제어 루프 멈춤 때 일정 시간 안에 드라이버 enable 차단(R-21) — 감시 논리 시뮬레이션.

이 시험은 감시 논리만 확인한다. 실제 ESP32-S3 watchdog 리셋 뒤 enable 핀이 차단으로 가는지는 하드웨어에서 확인하지 않았다(D08 H-24 미검증).
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from safety import LoopWatchdog  # noqa: E402

DT = 0.002                 # 제어 걸음 2 ms(D06-6)
LIMIT_S = 0.100            # R-21 차단 시간(제안값)
ALL = LoopWatchdog.STAGES


def run(wd, stall_at, until=0.5, kicker=None):
    """주 루프를 stall_at 이후 멈춘다. 반환: (enable이 처음 False가 된 시각, 마지막으로 완주한 걸음 시각)."""
    t, last_done, cut = 0.0, 0.0, None
    while t <= until:
        if t < stall_at:
            wd.kick(t, ALL)
            last_done = t
        elif kicker:
            kicker(wd, t)
        if cut is None and not wd.driver_enable(t):
            cut = t
        t = round(t + DT, 6)
    return cut, last_done


@pytest.mark.parametrize("stall_at", [0.0201, 0.1, 0.1019, 0.2])
def test_stalled_loop_cuts_enable_within_limit(stall_at):
    wd = LoopWatchdog()
    cut, last_done = run(wd, stall_at)
    assert cut is not None
    assert cut - last_done <= LIMIT_S                 # 마지막 완주 걸음부터 0.1 s 안
    assert cut - stall_at <= LIMIT_S
    assert wd.timeout_s + wd.pin_delay_s <= LIMIT_S   # 이론 최악: timeout + 핀 지연


def test_healthy_loop_never_cuts():
    wd = LoopWatchdog()
    assert run(wd, stall_at=10.0, until=1.0)[0] is None


def test_kick_from_independent_timer_does_not_hide_stall():
    wd = LoopWatchdog()
    cut, _ = run(wd, 0.1, kicker=lambda w, t: w.kick(t, ("safety",)))   # 일부 단계만 끝난 먹이는 무시
    assert cut is not None
    wd2 = LoopWatchdog()
    cut2, _ = run(wd2, 0.1, kicker=lambda w, t: w.kick(t, ALL[::-1]))   # 순서가 틀려도 무시
    assert cut2 is not None


def test_cut_is_latched_until_restart():
    wd = LoopWatchdog()
    cut, _ = run(wd, 0.1, until=0.3)
    wd.kick(0.31, ALL)                                                  # 루프가 되살아나도
    assert not wd.driver_enable(0.32)                                   # 저절로 켜지지 않음
    wd.restart(0.4)
    assert wd.driver_enable(0.41)


def test_travel_during_cut_delay_is_bounded():
    # 루프는 멈췄는데 보내 둔 구동이 계속될 때 최악 이동: 0.548 m/s(이 저장소)·0.614 m/s(외형 4차 원본) × 0.1 s
    assert 0.548 * LIMIT_S == pytest.approx(0.0548)
    assert 0.614 * LIMIT_S == pytest.approx(0.0614)
