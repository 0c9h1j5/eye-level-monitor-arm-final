"""사다리꼴 속도 이동 시간(D06-5, R-03). 관절 명령 속도·가속 한도는 그대로 두고 삼각형 대신 사다리꼴을 쓴다."""
import math

import numpy as np
import pytest

from eye_level_arm.config import load_config
from eye_level_arm.control.motion import trapezoid_duration, trapezoid_progress

CFG = load_config()
POSE = CFG["pose_deg"] | {"rest": [CFG["rest"][f"j{k}_deg"] for k in range(1, 7)]}
SPEED = np.radians(CFG["joint"]["cmd_speed_deg_s"])
ACCEL = np.radians(CFG["joint"]["cmd_accel_deg_s2"])


def rad(q_deg):
    return tuple(math.radians(v) for v in q_deg)


def triangle_duration(a, b):
    d = np.abs(np.radians(np.subtract(b, a)))
    return max((2 * d / SPEED).max(), (2 * np.sqrt(d / ACCEL)).max())


@pytest.mark.parametrize("a,b,tri,trap", [
    ("rest", "sit", 5.00, 5.00),        # J2 55°가 속도 한도에 딱 닿는 경계라 같다
    ("sit", "recline", 5.5625, 5.28125),
    ("sit", "stand", 7.00, 6.00),
    ("recline", "retreat", 2.00, 2.00),     # 67.74 mm 후퇴, 2.0 s
    ("retreat", "stand", 3.52, 3.52),
    ("stand", "rest", 6.14, 5.57),
])
def test_trapezoid_is_never_slower_than_triangle(a, b, tri, trap):
    assert triangle_duration(POSE[a], POSE[b]) == pytest.approx(tri, abs=0.005)
    assert trapezoid_duration(rad(POSE[a]), rad(POSE[b])) == pytest.approx(trap, abs=0.005)


@pytest.mark.parametrize("a,b", [("sit", "recline"), ("sit", "stand"), ("rest", "sit"), ("recline", "retreat")])
def test_profile_respects_joint_speed_and_accel_limits(a, b):
    qa, qb = np.array(rad(POSE[a])), np.array(rad(POSE[b]))
    total = trapezoid_duration(qa, qb)
    dt = 1e-3
    t = np.arange(0, total + dt, dt)
    s = np.array([trapezoid_progress(qa, qb, x) for x in t])
    assert s[0] == 0 and s[-1] == pytest.approx(1)
    assert np.all(np.diff(s) >= -1e-12)
    vel = np.outer(np.gradient(s, dt), np.abs(qb - qa))
    acc = np.outer(np.diff(s, 2) / dt ** 2, np.abs(qb - qa))
    assert np.all(vel <= SPEED * (1 + 1e-3))
    assert np.all(np.abs(acc) <= ACCEL * (1 + 1e-3))
    # 가장 빠듯한 관절이 속도나 가속 한도에 닿는다(최소 시간)
    assert (vel / SPEED).max() == pytest.approx(1, abs=0.01) or (np.abs(acc) / ACCEL).max() == pytest.approx(1, abs=0.01)


def test_no_motion_takes_no_time():
    q = rad(POSE["sit"])
    assert trapezoid_duration(q, q) == 0
    assert trapezoid_progress(q, q, 0.0) == 1
