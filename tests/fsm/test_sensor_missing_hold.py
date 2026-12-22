"""센서 값이 빠지면 판단 층이 S7로 멈추고, 값이 돌아와도 제거 확인과 새 승인 전에는 움직이지 않는다(D08 H-02)."""
from eye_level_arm.interfaces import Clearances, MovePlan
from eye_level_arm.safety.safety import gap_violation, tof_nearest

from test_fsm_recline import in_state, obs

FAR = Clearances(0.5, 0.5)


def violation(readings):
    return gap_violation(Clearances(tof_nearest(readings), 0.5), FAR, 0.02)


def test_missing_sensor_stops_a_move():
    f = in_state("S3")
    c = f.step(obs(1.0, plan=MovePlan("ok", (0, 0, 0, 0, 0, 0), q_from=(0.0,) * 6), gap_violation=violation([0.5, None])))
    assert (c.state, c.action) == ("S7", "hold")
    c = f.step(obs(1.1, gap_violation=violation([0.5, 0.5])))
    assert c.action == "hold"                                  # 값이 돌아와도 바로 움직이지 않는다
