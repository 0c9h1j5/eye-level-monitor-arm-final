import numpy as np
import pytest
from eye_level_arm.control import motion, target
from eye_level_arm.safety.safety import normal_goal, interlock_segment_ok, mechanical_ok


def test_day13_look_down():
    eye, gaze = [0,0,1], [0,.8660254,-.5]
    c, r = target.screen_target(eye, gaze, .6)
    assert np.allclose(c, [0,.6,1])
    assert np.allclose(r[:,1], [0,-1,0])
    assert motion.alignment_error(c,r[:,1],eye,gaze) == pytest.approx((.6,0,0))


def test_day13_settings(monkeypatch):
    monkeypatch.setitem(motion.CONFIG["alignment"], "tilt_deg", 0)
    plan = motion.plan_move(np.zeros(6), (0,-.76092,.48415), (0,1,0))
    assert plan.reason or plan.result != "ok"


@pytest.mark.parametrize("sign", [-1,1])
def test_day13_limits(sign):
    a,b = [np.radians([sign*x,0,0,0,0,0]) for x in (120,120.001)]
    assert normal_goal(a) and mechanical_ok(b)
    assert not normal_goal(b) and not interlock_segment_ok(a,b)


def test_day13_fold():
    a,b = [np.radians([0,-35,0,35,x,0]) for x in (0,90)]
    assert normal_goal(a)
    assert not normal_goal(b) and not interlock_segment_ok(a,b)


@pytest.mark.parametrize("z,expected", [(.68950,50), (.84553,50), (1.0171,150), (1.025,None)])
def test_day13_stand(z,expected):
    from eye_level_arm.control.ik import panel
    p = motion.plan_move(np.zeros(6), (0,-.80789,z), (0,1,0))
    if expected is None:
        assert p.result == "no_solution"
        return
    assert p.result == "ok"
    if z == 1.0171:
        assert motion.standing_drop((0,-.80789,z), (0,1,0)) == pytest.approx(143.82, abs=.01)
    assert getattr(p,"drop_mm",0) == pytest.approx(expected, abs=.01)
    y,h,a = panel(p.q_goal)
    assert .5 <= np.hypot(y+.80789,h-z) <= .7
    assert abs(h-z+p.drop_mm/1000) <= .030000001 and abs(np.degrees(a)) <= 10


def test_day13_outside_return():
    from eye_level_arm.run import descent_segment_ok, REST, StopTorqueModel
    for q in ([150,0,0,0,0,0],[0,-35,0,35,90,0]):
        start=np.radians(q)
        p=motion.plan_descent(start, REST, descent_segment_ok, StopTorqueModel().ratio)
        assert p.result == "ok" and p.q_goal[0] == start[0]


@pytest.mark.parametrize("pose", ["sit","recline","stand"])
def test_day13_fov(pose):
    import mujoco as mj
    m=mj.MjModel.from_xml_path("scenes/desk_final.xml")
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key(pose).id)
    mj.mj_forward(m,d)
    c=d.cam("screen_cam")
    for point in [d.site("user_eye").xpos, d.site("user_shoulder_l").xpos + [0,.2,0]]:
        x,y,z=c.xmat.reshape(3,3).T@(point-c.xpos)
        assert -z > 0 and max(abs(y),abs(x)*.75) < -z*np.tan(np.radians(35))


def test_day13_profile():
    from eye_level_arm.run import Scenario, FLOOR_Z
    for h in [150,185]:
        sc = Scenario(height_cm=h)
        sc.update(25.)
        assert sc.eye(28.)[0][2]-FLOOR_Z == pytest.approx(.00936*h)


def test_day13_reject_interior_fold():
    # 두 끝에서 전방이나 중간에서 후방이 되는 관절 직선
    from eye_level_arm.safety.safety import front_margin_mm
    a,b=np.radians([[0, 10.51,-50.73,27.38,-65.87,73.64], [0,-22.84,-25.67,29.17,-35.33,-54.36]])
    assert front_margin_mm(a)>0 and front_margin_mm(b)>0
    assert not interlock_segment_ok(a,b)
    assert normal_goal(a) and normal_goal(b)
    assert front_margin_mm((a+b)/2)<0


def test_day13_zero_front_boundary():
    from eye_level_arm.safety.safety import front_margin_mm
    from scipy.optimize import brentq
    def pose(x):
        return np.radians([0,-35,0,35,x,0])
    limit = brentq(lambda x:front_margin_mm(pose(x)),0,90)
    inside,outside = pose(limit-.0001),pose(limit+.0001)
    assert normal_goal(inside) and not normal_goal(outside)
    assert interlock_segment_ok(pose(0),inside)
    assert not interlock_segment_ok(inside,outside)


def test_day13_low_reach_distance_margin():
    from eye_level_arm.control.ik import panel
    plan = motion.plan_move(np.radians([0,19.62,-32.56,44.94,0,0]), (0,-.80789,.6895),(0,1,0))
    y,z,_=panel(plan.q_goal)
    assert np.hypot(y+.80789,z-.6895) >= .510
    assert motion.standing_entry(plan, (0,-.80789,.6895), plan.drop_mm) <= 5.2
    assert sum(plan.durations_s) == pytest.approx(4.72827, abs=.00001)


def test_day13_camera_at_150_mm_below_eye():
    """광학 경계만 검사한다. 이 눈높이에서 150 mm가 계획상 최상위라는 뜻은 아니다."""
    import mujoco as mj
    m = mj.MjModel.from_xml_path("scenes/desk_final.xml")
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("stand").id)
    d.qpos[:6] = np.radians([0,0,-58,48,0,0])
    mj.mj_forward(m,d)
    cam = d.cam("screen_cam")
    eye = d.site("user_eye").xpos.copy()
    eye[2] = d.site("panel_front").xpos[2]+.150
    for p in [eye, eye+[.222,.15,-.222], eye+[-.222,.15,-.222]]:
        x,y,z = cam.xmat.reshape(3,3).T @ (p-cam.xpos)
        assert max(abs(y), .75*abs(x)) < -z*np.tan(np.radians(35))


def test_standing_entry_matches_commands():
    from eye_level_arm.control.ik import panel
    eye = (0., -.80789, .873)
    start = np.radians(motion.CONFIG["pose_deg"]["sit"])
    plan = motion.plan_move(start, eye, (0,1,0))
    points = (*plan.waypoints, plan.q_goal)
    first = None
    for t in np.arange(0., sum(plan.durations_s), .005)[::-1]:
        y,z,_ = panel(motion.route_command(start, points, plan.durations_s, t))
        if not (.5 <= np.hypot(y-eye[1], z-eye[2]) <= .7 and abs((z-eye[2])*1000+plan.drop_mm) <= 30):
            break
        first = t
    assert motion.standing_entry(plan, eye, plan.drop_mm) == pytest.approx(first)


def test_standing_case_budget_and_same_goal():
    eye, gaze = (0., -.80789, .78), (0, 1, 0)
    cases = tuple(motion.standing_cases(eye, gaze))
    assert len(cases) == 9
    for axis in (1, 2):
        assert sorted({round(point[axis]-eye[axis], 6) for point, _ in cases}) == [-.0205, 0, .0205]
    start = np.radians(motion.CONFIG["pose_deg"]["sit"])
    plan = motion.plan_move(start, eye, gaze)
    worst = max(motion.standing_entry(plan, point, drop) for point, drop in cases)
    assert motion.standing_entry(plan, eye, plan.drop_mm, cases=cases) == pytest.approx(worst)
    high = (0., -.80789, 1.02074)
    goal = np.radians([0, -6, -52, 48, 0, 0])
    assert not motion.can_keep_standing(goal, high, 150)
    assert motion.can_keep_standing(goal, high, 150, goal.copy())
    assert not motion.can_keep_standing(goal, high, 150, start)
