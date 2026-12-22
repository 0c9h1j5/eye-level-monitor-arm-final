import pytest

from eye_level_arm.interfaces import Observation, PersonState, PostureEvents


@pytest.fixture
def sample():
    def make(t, *, palm=False, **kw):
        person = PersonState(True, t, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1), (0.2, 0, 1),
                             palm, False, False)
        fields = dict(t=t, person=person, events=PostureEvents(False, False, False, False),
                      last_heartbeat_s=t, button=False, encoder_fault=False, gap_violation=False,
                      gap_recovered=False, plan=None, aligned=False, stopped=True,
                      q_now=(0.0,) * 6)
        return Observation(**{**fields, **kw})
    return make
