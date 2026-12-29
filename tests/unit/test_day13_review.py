import csv
import numpy as np
import pytest

from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import plan_move, plan_descent
from eye_level_arm.run import CFG, REST, StopTorqueModel, descent_segment_ok, run, segment_ok


def test_offset_standing():
    p = plan_move(np.radians([0,19,-20,34,0,0]), (0,-.730,1.), (0,1,0),
                  segment_ok, StopTorqueModel().ratio)
    assert p.result == "ok" and 126.718 < p.drop_mm <= 127.22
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
    assert float(rows[-1]["drop_mm"]) == pytest.approx(64.7420168, abs=.001)
