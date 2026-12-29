import numpy as np
import eye_level_arm.run as r


def test_113_refusal_counts_from_first_outage_tick(tmp_path, monkeypatch):
    q = np.radians([13.8,15,-15,-10,60,30])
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
    r.run(tmp_path, [(4.1, "end")])
    assert (tmp_path/"events.jsonl").read_text().count('"descend_plan": "blocked"') == 1
    assert np.array_equal(ex.q_cmd, q)
    for t, cmd, wait in commands:
        assert cmd.action == ("hold" if t < 4 else "short_brake")
        assert cmd.state == "outage" and cmd.power == "reserve"
        if t:
            assert cmd.warning_sound and cmd.message
        assert abs(wait - min(t, 4)) < 1e-9
