"""목표 자세에서 정전 복귀 경로가 없으면 그 자세로 가지 않는다(명세 decision_fsm 28)."""
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, ReturnCheck
from eye_level_arm.safety.return_route import has_return

from test_review3_counterexamples import frame, Z
from eye_level_arm.interfaces import SelfCheck

GOAL = (0.12, 0.0, 0.0, 0.0, 0.0, 0.0)


def plan():
    return MovePlan("ok", GOAL, q_from=Z, durations_s=(4.0,))


def ready(return_check):
    f = Fsm(return_check=return_check)
    for t, kw in [(-1.0, dict(checks=SelfCheck(True, True, True))), (-0.7, dict(registered=True)), (-0.3, dict(palm=True))]:
        c = f.step(frame(t, **kw))
    assert c.action == "plan"
    return f


def judge(per_posture_by_order):
    """순서별·사람 자세별 최소 거리(m) 표로 만든 판정 함수(시험용)."""
    def evaluate(order):
        mm = per_posture_by_order.get(order)
        return None if mm is None else ReturnCheck(person_min_m=mm, collisions=0, interlock_violations=0, duration_s=20.0)
    return lambda q_goal: has_return(evaluate)


def test_goal_with_return_route_for_all_postures_is_approved():
    f = ready(judge({"O1": {"sit": 0.09, "recline": 0.06, "stand": 0.051}}))
    assert f.step(frame(0, plan=plan())).action == "move"


def test_goal_safe_only_for_seated_person_is_refused():
    # 앉은 사람만 보면 통과하지만 서 있는 사람에게 복귀 중 50 mm를 못 지키는 목표(경로 14·168·207과 같은 경우)
    f = ready(judge({"O1": {"sit": 0.09, "recline": 0.2, "stand": 0.033}, "O4": {"sit": 0.1, "recline": 0.2, "stand": 0.04}}))
    c = f.step(frame(0, plan=plan()))
    assert (c.state, c.action) == ("S7", "hold")


def test_failing_judge_refuses():
    def broken(q_goal):
        raise RuntimeError("판정 자료 없음")
    c = ready(broken).step(frame(0, plan=plan()))
    assert (c.state, c.action) == ("S7", "hold")


def test_without_judge_behaviour_is_unchanged():
    assert ready(None).step(frame(0, plan=plan())).action == "move"
