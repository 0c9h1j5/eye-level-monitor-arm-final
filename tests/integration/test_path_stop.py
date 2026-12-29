"""계획 경로마다 정지 토크 검사(D06-4 정지 감속, 명세 control_motion 8·decision_fsm 24·25).

경로를 400점으로 나눠 각 점에서 150 ms로 멈출 때 J2~J4 필요 토크 × 1.35 ÷ 전류 한도를 구하고, 0.95를 넘으면 그 이동
전체의 시간을 늘린다. 모델은 최종 외형 질량(models/final/inertia_exterior.json)이며 실제 정지 전류는 실물 시험 항목이다.
"""
import math

import numpy as np
import pytest

from eye_level_arm.config import load_config
from eye_level_arm.control.motion import route_command, stop_checked_duration, stop_ratio_along, trapezoid_duration
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, Observation, PersonState, PostureEvents, SelfCheck
from eye_level_arm.io.sim import StopTorqueModel
from eye_level_arm.safety.safety import normal_goal

CFG = load_config()
POSE = dict(CFG["pose_deg"]) | {"rest": [CFG["rest"][f"j{k}_deg"] for k in range(1, 7)]}
RATIO = StopTorqueModel().ratio
# 탐색으로 찾은, 규칙(운전 범위·연동·여섯 축)을 지키면서 최소 시간이면 0.95를 넘는 직선(사다리꼴 최소 시간에서 약 97 %)
PREVIOUS_PATH = ((-48.4, -25.5, -78.6, 9.3, 53.6, -20.4), (-134.1, 19.8, -0.2, 47.6, -33.7, -90.9))
# 기존 경로는 첫 점부터 J5가 2.593 N·m라 시간을 늘려도 허용할 수 없다.
WORST_PATH = ((*PREVIOUS_PATH[0][:4], 37, -20.4), PREVIOUS_PATH[1])


def rad(q):
    return np.radians(np.asarray(q, float))


@pytest.mark.parametrize("a,b,j4", [("rest", "sit", 69.6), ("sit", "recline", 71.2), ("sit", "stand", 69.6),
                                    ("recline", "stand", 67.8), ("stand", "recline", 76.7), ("stand", "sit", 71.3),
                                    ("recline", "sit", 70.0), ("sit", "rest", 73.3)])
def test_representative_transitions_keep_their_time(a, b, j4):
    qa, qb = rad(POSE[a]), rad(POSE[b])
    duration, scale, worst = stop_checked_duration(qa, qb, RATIO)
    assert scale == 1.0 and duration == pytest.approx(trapezoid_duration(qa, qb))
    assert worst <= 0.95
    assert worst * 100 >= j4 - 0.05   # 대표 전환의 최대(J4 또는 J2)


def test_worst_path_is_stretched_into_limit():
    qa, qb = rad(WORST_PATH[0]), rad(WORST_PATH[1])
    old = rad(PREVIOUS_PATH[0])
    assert not normal_goal(old)
    assert stop_ratio_along(old, qb, RATIO) > .98
    assert stop_checked_duration(old, qb, RATIO)[2] <= .95
    assert not normal_goal(qa) and not normal_goal(qb)  # 뒤 접기 및 J1 −134.1°
    assert stop_ratio_along(qa, qb, RATIO) > 0.95                   # 검사를 끄면(최소 시간) 넘는다
    duration, scale, worst = stop_checked_duration(qa, qb, RATIO)
    assert scale < 1.0 and duration > trapezoid_duration(qa, qb)
    assert worst <= 0.95


def obs(t, **kw):
    person = PersonState(True, t, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1.0), (0.2, 0, 1.0), False, False, False)
    base = dict(t=t, person=person, events=PostureEvents(False, False, False, False), last_heartbeat_s=t, button=False,
                encoder_fault=False, gap_violation=False, gap_recovered=False, plan=None, aligned=False)
    return Observation(**{**base, **kw})


def _fsm():
    f = Fsm(stop_ratio=RATIO)
    f.step(obs(-3, checks=SelfCheck(True, True, True)))
    f.step(obs(-2, registered=True))
    f.step(obs(-1, events=PostureEvents(False, False, True, False)))
    f.state = "S3"
    return f


def test_fsm_rejects_fold_even_if_stretched():
    qa, qb = rad(WORST_PATH[0]), rad(WORST_PATH[1])
    old = tuple(rad(PREVIOUS_PATH[0]))
    stretched = stop_checked_duration(old, qb, RATIO)[0]
    assert _fsm().step(obs(1, plan=MovePlan("ok", tuple(qb), q_from=old, durations_s=(stretched,)),
                           q_now=old)).action == "hold"
    t_min = trapezoid_duration(qa, qb)
    t_ok = stop_checked_duration(qa, qb, RATIO)[0]
    f = _fsm()
    assert f.step(obs(1, plan=MovePlan("ok", tuple(qb), q_from=tuple(qa), durations_s=(t_min,)), q_now=tuple(qa))).action == "hold"
    f = _fsm()
    assert f.step(obs(1, plan=MovePlan("ok", tuple(qb), q_from=tuple(qa), durations_s=(t_ok,)), q_now=tuple(qa))).action == "hold"
    f = _fsm()
    assert f.step(obs(1, plan=MovePlan("ok", tuple(qb), q_from=tuple(qa)), q_now=tuple(qa))).action == "hold"   # 시간 없음


def test_fsm_accepts_representative_transition_at_minimum_time():
    qa, qb = rad(POSE["sit"]), rad(POSE["stand"])
    f = _fsm()
    c = f.step(obs(1, plan=MovePlan("ok", tuple(qb), q_from=tuple(qa), durations_s=(trapezoid_duration(qa, qb),)), q_now=tuple(qa)))
    assert c.action == "move" and c.speed_scale is None


def test_recovery_from_below_operating_floor_moves_only_j3_slowly():
    start = tuple(rad((0, 10, -120, 35, 0, 0)))           # 손으로 밀었거나 이전 기록: J3 −120° (운전 하한 −85° 밖)
    inside = tuple(rad((0, 10, -80, 35, 0, 0)))           # J3만 올림
    k = CFG["joint"]["recovery_speed_scale"]
    slow = trapezoid_duration(start, inside, k)
    c = _fsm().step(obs(1, plan=MovePlan("ok", inside, q_from=start, durations_s=(slow,)), q_now=start))
    assert c.action == "move" and c.speed_scale == k
    # 실행기는 계획 시간을 쓰므로, 최소 시간(×1.0)으로 보낸 되돌림은 속도 비율을 넘어 거부한다
    fast = stop_checked_duration(start, inside, RATIO)[0]
    assert _fsm().step(obs(1, plan=MovePlan("ok", inside, q_from=start, durations_s=(fast,)), q_now=start)).action == "hold"
    assert _fsm().step(obs(1, plan=MovePlan("ok", inside, q_from=start), q_now=start)).action == "hold"
    # 계획 시간으로 실행한 명령의 J3 최고 속도는 명령 상한 × 0.10 이하다
    t = np.linspace(0, slow, 2001)
    q = np.array([route_command(start, [inside], [slow], x) for x in t])
    peak = np.degrees(np.max(np.abs(np.diff(q[:, 2]) / np.diff(t))))
    assert peak <= CFG["joint"]["cmd_speed_deg_s"][2] * k + 1e-6
    moved_j2 = tuple(rad((0, 11, -80, 35, 0, 0)))
    assert _fsm().step(obs(1, plan=MovePlan("ok", moved_j2, q_from=start, durations_s=(slow * 2,)), q_now=start)).action == "hold"
    # 되돌리는 속도(×0.10)에서는 정지 토크가 95 % 안이다
    assert stop_ratio_along(start, inside, RATIO, scale=k) <= 0.95


def test_operating_floor():
    assert normal_goal(rad((0, 10, -85, 35, 0, 0)))
    assert not normal_goal(rad((0, 10, -85.01, 35, 0, 0)))
    assert math.isclose(CFG["joint"]["j3_min_deg"], -164.2)     # 기구 범위는 그대로


def test_worsening_recovery_needs_support():
    start = tuple(rad((0, -35, -164, 10, 0, 0)))
    goal = tuple(rad((0, -35, 0, 10, 0, 0)))
    plan = MovePlan("ok", goal, q_from=start, durations_s=(76.25,))
    c = _fsm().step(obs(1, plan=plan, q_now=start))
    assert c.action == "hold" and "지지" in c.message


def test_stop_samples_share_limits_without_changing_commands(monkeypatch):
    from eye_level_arm.control import motion
    from unittest.mock import Mock

    a, b = map(rad, WORST_PATH)
    times = np.linspace(0, trapezoid_duration(a, b, .83), 400)
    expected = [motion.trapezoid_state(a, b, t, .83) for t in times]
    limits = Mock(wraps=motion._progress_limits)
    monkeypatch.setattr(motion, "_progress_limits", limits)
    samples = []

    def measure(q, v):
        samples.append((q, v))
        return [0, 0, 0]

    stop_ratio_along(a, b, measure, .83)
    np.testing.assert_array_equal(samples, [(a+(b-a)*s, (b-a)*v) for s,v in expected])
    assert limits.call_count == 1
