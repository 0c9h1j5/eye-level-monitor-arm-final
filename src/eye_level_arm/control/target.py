"""눈과 시선에서 화면 목표를 정한다(R-01·02·14). 화면 가운데를 시선 위 거리 distance에 두고 화면 법선이 눈을 보게 한다."""
from __future__ import annotations

import numpy as np


def effective_gaze(gaze):
    g = np.array(gaze, float)
    g[2] = max(g[2], 0.)
    return g / np.linalg.norm(g)


def screen_target(eye, gaze, distance) -> tuple:
    """눈 위치(m), 시선 방향 단위벡터, 눈–화면 거리(m) → (화면 가운데 위치, 회전행렬 3×3, 두 번째 열이 눈을 향한 화면 법선)."""
    g = effective_gaze(gaze)
    center = np.asarray(eye, float) + g * distance
    normal = -g
    x = np.array([1.0, 0.0, 0.0])
    up = np.cross(x, normal); up = up / np.linalg.norm(up)
    return center, np.column_stack([x, normal, up])
