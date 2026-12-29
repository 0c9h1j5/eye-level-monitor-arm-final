"""같은 2 ms 관측에 들어온 정렬·예비 전원 부족·고정 입력을 실행기까지 확인한다."""
import numpy as np
import pytest

import eye_level_arm.run as r


@pytest.mark.parametrize("event,t0", [("reserve", 19.8), ("reserve", 19.95), ("fist", 19.8), ("absent", 19.8)])
def test_cancel_in_executor(tmp_path, monkeypatch, event, t0):
    sample, command = r.Observation, r.Executor.command
    history, angles = [], []

    def inject(**kw):
        obs = sample(**kw)
        tick = round(obs.t, 3)
        if tick >= t0:
            obs.reserve_ok = tick != t0
            obs.person.fist_new = tick == t0 and event == "fist"
            obs.events.absent = tick == t0 and event == "absent"
            if event != "reserve" and tick > t0:
                obs.posture_moving, obs.move_toward_person = True, False
            history.append((tick, obs.stopped))
        return obs

    def record(self, t):
        q = command(self, t)
        if round(t, 3) >= t0:
            angles.append(np.degrees(q))
        return q

    monkeypatch.setattr(r, "Observation", inject)
    monkeypatch.setattr(r.Executor, "command", record)
    r.run(tmp_path, [*r.SCRIPT[:-1], (22., "end")], seed=114)
    n = round(.15 / r.DT)
    assert 18 < angles[0][1] < angles[n][1] < 20
    assert np.allclose(angles[n:round(2/r.DT)], angles[n], rtol=0, atol=1e-7)
    stop = next(t for t, stopped in history if stopped)
    print(event, t0, angles[0][1], angles[n][1], stop)
    assert t0 < stop <= t0 + 1
    assert all(stopped for t, stopped in history if stop <= t < t0 + 2)


@pytest.mark.parametrize("pulse", ["low", "absent", "normal"])
def test_finish_until_next_posture(tmp_path, monkeypatch, pulse):
    records = []

    class Probe(r.Fsm):
        def step(self, obs):
            if obs.t == 19.950 and pulse != "normal":
                obs.reserve_ok = False
                obs.events.absent = pulse == "absent"
            cmd = super().step(obs)
            if obs.t >= 19.950:
                records.append(cmd)
            return cmd

    monkeypatch.setattr(r, "Fsm", Probe)
    r.run(tmp_path, [*r.SCRIPT[:-1], (31., "end")], seed=114)
    if pulse != "normal":
        assert records[0].warning_sound and "전원" in records[0].message
    assert any(c.action == "plan" for c in records) == (pulse == "normal")
    assert any(c.action == "move" for c in records) == (pulse == "normal")


@pytest.mark.parametrize("onset", [20.656, 20.658, 20.680, None])
def test_finish_until_physical_stop(tmp_path, monkeypatch, onset):
    commands, stops = [], []
    original = r.Executor.stop

    def stop(self, t):
        if t >= 20.656:
            stops.append(t)
        return original(self, t)

    class Probe(r.Fsm):
        def step(self, obs):
            if onset is not None and onset <= obs.t < onset + (.5 if onset == 20.680 else .002):
                obs.reserve_ok = False
            cmd = super().step(obs)
            if obs.t >= 20.656:
                commands.append((obs.t, obs.stopped, cmd))
            return cmd

    monkeypatch.setattr(r.Executor, "stop", stop)
    monkeypatch.setattr(r, "Fsm", Probe)
    r.run(tmp_path, [*r.SCRIPT[:-1], (31., "end")], seed=114)
    if onset is not None:
        _, stopped, cmd = next(row for row in commands if row[0] == onset)
        assert not stopped and cmd.warning_sound and "전원" in cmd.message
        assert stops == ([onset] if onset < 20.658 else [])
    else:
        assert next(t for t, stopped, _ in commands if stopped) == pytest.approx(20.708, abs=1e-9)
    for action in ("plan", "move"):
        assert any(c.action == action for _, _, c in commands) == (onset is None)
