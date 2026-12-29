"""11일차, FSM 없이 장면·센서와 이동을 차례로 확인한다."""
import numpy as np

from eye_level_arm.run import (ArmSim, DT, Executor, REST, Scenario, StopTorqueModel,
                               alignment_error, plan_move, segment_ok)


def test_demo_sensor():
    sim = ArmSim(REST)
    scene = Scenario()
    sim.set_eye(scene.eye(0)[0])
    person = scene.sample(0, sim)
    np.testing.assert_allclose(person.eye, sim.data.mocap_pos[0], atol=.0005)
    np.testing.assert_allclose(person.shoulder_l, [-.2, -.81092, .28415], atol=.0005)
    print("eye, shoulder", person.eye, person.shoulder_l)


def test_demo_move():
    sim = ArmSim(REST)
    scene = Scenario()
    person = scene.sample(0, sim)
    plan = plan_move(sim.q, person.eye, person.gaze, segment_ok, StopTorqueModel().ratio)
    assert plan.result == "ok"
    executor = Executor(REST)
    executor.start(plan, 0)
    for k in range(int(6 / DT)):
        sim.step(executor.command(k * DT))
    distance, error, tilt = alignment_error(*sim.screen(), *scene.eye(6))
    print("distance, error, tilt", distance, error, tilt)
    assert .5 <= distance <= .7 and abs(error) <= 30 and tilt <= 10
