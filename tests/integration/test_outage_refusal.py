import numpy as np
import eye_level_arm.run as r


def outage(tmp_path, monkeypatch, q, end):
    sim, ex, observation = r.ArmSim(q), r.Executor(q), r.Observation
    commands = []

    class Recorder(r.Fsm):
        def step(self, obs):
            cmd = super().step(obs)
            commands.append((obs.t, cmd, self.track.wait_used))
            return cmd

    monkeypatch.setattr(r, "ArmSim", lambda _: sim)
    monkeypatch.setattr(r, "Executor", lambda _: ex)
    monkeypatch.setattr(r, "Observation", lambda **kw: observation(external_power=False, **kw))
    monkeypatch.setattr(r, "Fsm", Recorder)
    r.run(tmp_path, [(end, "end")])
    return commands, ex


def test_113_refusal_counts_from_first_outage_tick(tmp_path, monkeypatch):
    q = np.radians([13.8,15,-15,-10,60,30])
    commands, ex = outage(tmp_path, monkeypatch, q, 4.1)
    assert (tmp_path/"events.jsonl").read_text().count('"descend_plan": "blocked"') == 1
    assert np.array_equal(ex.q_cmd, q)
    for t, cmd, wait in commands:
        assert cmd.action == ("hold" if t < 4 else "short_brake")
        assert cmd.state == "outage" and cmd.power == "reserve"
        if t:
            assert cmd.warning_sound and cmd.message
        assert abs(wait - min(t, 4)) < 1e-9

        if t >= 4:
            assert "안착 미확인" in cmd.message


def test_185_motion_without_contact_is_not_landing(tmp_path, monkeypatch):
    q = np.radians([7.1,15,-25,20,93,-60])
    commands, ex = outage(tmp_path, monkeypatch, q, 30.)
    assert (tmp_path/"events.jsonl").read_text().count('"descend_plan": "ok"') == 1
    assert r.at_rest_cmd(ex.q_cmd) and ex.q_cmd[0] == q[0]
    transitions = [(t, cmd.action) for i,(t,cmd,_) in enumerate(commands)
                   if not i or commands[i-1][1].action != cmd.action]
    assert transitions == [(0., "hold"), (.002, "descend"), (12579*r.DT, "hold"),
                           (14578*r.DT, "short_brake")]
