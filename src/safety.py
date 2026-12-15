"""간격·고장 감시. 매 걸음 돈다. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np

    from interfaces import Clearances


def clearances(model, data) -> Clearances:
    """장면 상태 → 물건·책상, 사람 최단 거리

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).

    Returns:
        물건·책상, 사람 최단 거리.

    단위: m. 근거: R-08, R-10, D08.
    """
    raise NotImplementedError


def path_clearances(model, data, q_from, q_to) -> Clearances:
    """길의 시작·끝 관절각 → 길 전체 최소 간격

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        q_from: 출발 관절각 6개(rad).
        q_to: 도착 관절각 6개(rad).

    Returns:
        길 전체 최소 간격.

    단위: rad → m. 근거: D06-5 경로 표.
    """
    raise NotImplementedError


def gap_violation(clearance, previous, dt) -> bool:
    """지금·직전 간격, 그 사이 시간 → 간격 − 다가가는 속도 × 0.60 s가 사람 50 mm 미만

    Args:
        clearance: 지금 최단 거리 묶음(Clearances, m).
        previous: 직전 최단 거리 묶음(Clearances, m).
        dt: 두 값 사이 시간(s).

    Returns:
        지금 서도 R-10을 못 지키면 True. 멀어지는 속도는 0으로 본다.

    0.60 s = 감지 지연 상한 0.1 s + R-11 버튼 한도 1 s의 절반(등감속). 실제 정지가 0.6 s여도 같은 값을 쓴다(2026-12-11 확정).
    센서가 그 거리(외형 4차 속도에서 약 420 mm)를 보는지는 확인 필요. 단위: m, s. 근거: R-10, D06-5.
    """
    raise NotImplementedError


def encoder_fault(q_command, q_encoder, limit_rad) -> bool:
    """명령 관절각, 엔코더 값, 임계(확인 필요) → 고장

    Args:
        q_command: 명령한 관절각 6개(rad, 중력 보상분 제외).
        q_encoder: 엔코더 관절각 6개(rad).
        limit_rad: 고장으로 볼 오차 임계(rad, 값 확인 필요).

    Returns:
        고장.

    단위: rad. 근거: D08 H-05.
    """
    raise NotImplementedError


def link_alive(last_heartbeat_s, t, timeout_s) -> bool:
    """PC 신호를 마지막으로 받은 시각 → 연결 정상인가

    Args:
        last_heartbeat_s: PC 신호를 마지막으로 받은 시각(s).
        t: 시각 또는 경과 시간(s).
        timeout_s: 끊김으로 볼 시간(s). R-18은 0.4 s(정지 0.6 s를 더해 1 s 안).

    Returns:
        연결 정상인가.

    단위: s. 근거: R-18, D06-5 S6.
    """
    raise NotImplementedError


def hold_command(model, data) -> np.ndarray:
    """지금 자세 → 그 자세를 유지하는 data.ctrl(0으로 보내지 않음)

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).

    Returns:
        그 자세를 유지하는 data.ctrl(0으로 보내지 않음).

    단위: rad. 근거: R-11.
    """
    raise NotImplementedError


def brake_command(state, joint_speed, still_s, probe) -> tuple:
    """상태, 관절 속도, 속도 0이 이어진 시간, S0 탐침 요청 → J2·J3 풀기(True)·걸기(False) 2개 (2026-12-09 팀 확정: J4·J5에는 브레이크 없음)

    Args:
        state: 지금 상태 이름("S0"·"S1"·...).
        joint_speed: 관절 속도 6개(rad/s).
        still_s: 속도 0이 이어진 시간(s). 0.3 s 넘으면 걸기.
        probe: S0에서 방향을 알려 주려고 잠깐 풀겠다는 요청.

    Returns:
        J2·J3 풀기(True)·걸기(False) 2개. 전원이 없으면 걸림이 기본이다.

    단위: rad/s, s. 근거: R-19, D06-5 브레이크 동작.
    """
    raise NotImplementedError

