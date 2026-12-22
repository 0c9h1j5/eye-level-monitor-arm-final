"""역기구학(control/ik.py)과 화면 목표(control/target.py). D04 U-05, D06-3."""
import math

import numpy as np
import pytest

from eye_level_arm.config import load_config
from eye_level_arm.control.ik import panel, solve
from eye_level_arm.control.target import screen_target

POSE = load_config()["pose_deg"]
G = math.radians(32)
EYES = {"sit": ((0, -0.76092, 0.48415), (0, 1, 0)), "recline": ((0, -1.04641, 0.18761), (0, math.cos(G), math.sin(G))),
        "stand": ((0, -0.80789, 0.84553), (0, 1, 0))}


@pytest.mark.parametrize("name,d", [("sit", 0.60), ("recline", 0.66), ("stand", 0.60)])
def test_three_postures_solve_within_2mm(name, d):
    eye, gaze = EYES[name]
    center, rot = screen_target(eye, gaze, d)
    q = solve(center, rot, np.radians(POSE[name]))
    assert q is not None
    y, z, _ = panel(q)
    assert math.hypot(y - center[1], z - center[2]) < 2e-3


def test_unreachable_target_returns_none():
    center, rot = screen_target((0, -2.0, 0.5), (0, 1, 0), 0.0)   # J1 축에서 2 m
    assert solve(center, rot, np.radians(POSE["sit"])) is None


def test_target_normal_faces_eye():
    center, rot = screen_target((0, -0.7, 0.5), (0, 1, 0), 0.6)
    np.testing.assert_allclose(center, (0, -0.1, 0.5))
    np.testing.assert_allclose(rot[:, 1], (0, -1, 0), atol=1e-12)
