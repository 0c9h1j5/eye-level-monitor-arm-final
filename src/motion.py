"""길을 계획하고 매 걸음 관절 명령을 만든다. D06-6 모듈 표대로 만든 빈 틀(9일차). time_profile만 구현했고 나머지는 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    import mujoco

    from interfaces import MovePlan


T_MOVE = 4.0                    # s. R-03 이동
DT = 0.002                      # s. 제어 주기


def time_profile() -> tuple:
    """이동 한 번의 시간 계획 → (시각, 진행률) 표본

    4.0 s minimum jerk(진행률 s = 10u³ − 15u⁴ + 6u⁵, u = t / 4.0 s). 뒷벽이 없는 책상이 기본 전제라(2026-12-14 팀 결정)
    벽 가까이에서 속도를 낮추는 계획은 없다. 사람 쪽 일찍 감지(R-10)로 멈추는 것은 safety.gap_violation이 맡는다.

    Returns:
        (t, s): 시각(s)과 진행률 배열. t[-1] = 4.0.

    단위: s. 근거: R-03, D06-5.
    """
    t = np.linspace(0, T_MOVE, round(T_MOVE / DT) + 1)
    u = t / T_MOVE
    return t, 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def plan_move(model, data, q_from, eye, gaze) -> MovePlan:
    """현재 관절각, 눈, 시선 → 목표 관절각과 결과(ok·해 없음·토크 초과·길 막힘·거리 줄임)

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        q_from: 출발 관절각 6개(rad).
        eye: 눈 위치 x·y·z (m).
        gaze: 시선 방향 단위벡터.

    Returns:
        목표 관절각과 결과(ok·해 없음·토크 초과·길 막힘·거리 줄임).

    단위: m, rad. 근거: D06-5 TR-15·16·19, R-08·R-10, R-13.
    """
    raise NotImplementedError


def joint_command(model, data, q_from, q_goal, t) -> np.ndarray:
    """이동 시작·목표, 경과 시간 → data.ctrl(time_profile의 시간 계획 + 중력 보상 + 남은 오차 적분)

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        q_from: 출발 관절각 6개(rad).
        q_goal: 목표 관절각 6개(rad).
        t: 시각 또는 경과 시간(s).

    Returns:
        data.ctrl(time_profile의 시간 계획 + 중력 보상 + 남은 오차 적분).

    단위: rad, s. 근거: R-03, D08-D09 기획안 5절.
    """
    raise NotImplementedError


def alignment_error(model, data, eye, gaze) -> tuple:
    """장면 상태 → (눈–화면 거리 m, 기준선 오차 mm, 화면 면 오차 deg)

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        eye: 눈 위치 x·y·z (m).
        gaze: 시선 방향 단위벡터.

    Returns:
        (눈–화면 거리 m, 기준선 오차 mm, 화면 면 오차 deg).

    단위: m, mm, deg. 근거: R-01, R-02, R-14.
    """
    raise NotImplementedError
