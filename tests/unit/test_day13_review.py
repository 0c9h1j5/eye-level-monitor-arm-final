import csv
import numpy as np
import pytest

from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import plan_move, plan_descent
from eye_level_arm.run import CFG, REST, StopTorqueModel, descent_segment_ok, run, segment_ok


def test_offset_standing():
    p = plan_move(np.radians([0,19,-20,34,0,0]), (0,-.730,1.), (0,1,0),
                  segment_ok, StopTorqueModel().ratio)
    assert p.result == "ok" and p.drop_mm == pytest.approx(136.717879, abs=.000001)
    y,z,a = panel(p.q_goal)
    assert .5 <= np.hypot(y+.730,z-1) <= .7
    assert abs((z-1)*1000+p.drop_mm) <= 30 and abs(np.degrees(a)) <= 10


@pytest.mark.parametrize("pose", ["scene_stand", "recline"])
@pytest.mark.parametrize("angle", [-92,92])
def test_vertical_return(pose, angle):
    q = np.radians([*CFG["pose_deg"][pose][:5],angle])
    p = plan_descent(q, REST, descent_segment_ok, StopTorqueModel().ratio)
    assert p.result == "ok" and sum(p.durations_s) <= 30
    assert all(point[0] == q[0] for point in p.waypoints)


@pytest.mark.parametrize("height", [150,185])
def test_scaled_retreat(tmp_path,height):
    run(tmp_path, [(.5,"register"),(1.,"palm"),(12.,"to_recline"),(23.,"palm"),(26.,"end")],
        height_cm=height, logs=tmp_path)
    with (tmp_path/"trace.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert sum(r["state"] == "S10" for r in rows) == 20
    def y(row):
        return panel(np.radians([float(row[f"q{i}_deg"]) for i in range(1,7)]))[0]
    assert y(rows[-1])-y(rows[230]) >= .06774


def test_noisy_registered_eye(tmp_path):
    height = 150+35*22/29
    run(tmp_path, [(.5,"register"),(1.,"palm"),(12.,"to_recline"),(25.,"to_stand"),(36.,"end")],
        seed=222,height_cm=height,logs=tmp_path)
    with (tmp_path/"trace.csv").open() as f:
        rows=list(csv.DictReader(f))
    assert all(row["ok"] == "1" for row in rows[-11:])
    assert float(rows[-1]["drop_mm"]) == pytest.approx(74.7420168, abs=.001)


def test_offset_approach_speed():
    from eye_level_arm.control.motion import route_command
    start = np.radians([123.9,-10,-25,40,60,-92])
    p = plan_descent(start, REST, descent_segment_ok, StopTorqueModel().ratio)
    assert p.result == "ok" and sum(p.durations_s) <= 30
    assert np.degrees(p.waypoints[-2][1:3]) == pytest.approx([18.,55.4])
    t0 = sum(p.durations_s[:-2])
    path = [route_command(start, (*p.waypoints,p.q_goal), p.durations_s,t,descent=True)
            for t in np.arange(t0,sum(p.durations_s),.01)]
    velocity = np.degrees(np.diff(path,axis=0))/.01
    assert np.max(np.abs(velocity)) <= 1+1e-8
    assert np.max(np.abs(np.diff(velocity,axis=0)))/.01 <= 2+1e-8


@pytest.mark.parametrize("seed",[225,229])
def test_saturated_standing_deadline(tmp_path,seed):
    from eye_level_arm.run import Scenario, SCRIPT
    height = 150+35*(seed-200)/29
    sc = Scenario(seed=seed,height_cm=height)
    start = next(t for t,pose in sc.changes if pose=="stand")
    # 대본 길이를 유지해야 자세별 난수 소비 순서도 같다.
    script = [*SCRIPT[:-1], (34.,"end")]
    run(tmp_path,script,seed=seed,height_cm=height,logs=tmp_path)
    with (tmp_path/"trace.csv").open() as f:
        rows = list(csv.DictReader(f))
    window = [r for r in rows if start+6 <= float(r["t"]) <= start+7]
    assert len(window)==11 and all(r["ok"]=="1" for r in window)
