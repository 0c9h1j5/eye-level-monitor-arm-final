"""설치·초기 세팅 9단계 중 S0 부분(2026-12-14 승인 A안, D06-5 v1.11): 전원을 켜면 빈 팔이 장착 위치로 가 브레이크로 고정(TR-59), 모니터를 원터치로 끼워 달림 감지(TR-49), 센서 연결 확인(TR-60), 부하를 읽어 가스 스프링 나사로 균형. 앞 순서(전원 → 모니터 → 나사 균형, 2026-12-09)를 대체. 무게는 입력받지 않는다. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np


def estimate_mass(model, data, torque_estimate) -> float:
    """토크 추정 6개, 지금 자세 → 모니터 무게 추정(손목 J5)

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        torque_estimate: 토크 추정 6개(N·m, 출력축 엔코더 오차로 읽음).

    Returns:
        모니터 무게 추정(손목 J5).

    단위: N·m → kg. 근거: D06-5 S0, R-15·R-16.
    """
    raise NotImplementedError


def monitor_state(mass_kg, stable_s, threshold_kg, min_s) -> str:
    """J4·J5로 추정한 무게, 그 값이 이어진 시간, 달림 기준 무게, 확정 시간 → none·reading·attached

    Args:
        mass_kg: J4·J5 출력축 토크 추정에서 구한 무게(kg).
        stable_s: 추정이 안정하게(±0.3 kg, 값 확인 필요) 이어진 시간(s).
        threshold_kg: 모니터가 달렸다고 볼 최소 무게(제안 1.0 kg, 확인 필요).
        min_s: 달림을 확정하는 시간(제안 0.02 s, 확인 필요).

    Returns:
        none(모니터 없음, TR-48), reading(무게를 읽는 중), attached(달림, TR-49).

    단위: kg, s. 근거: D06-5 설치 순서 0·1단계, D08 H-19.
    """
    raise NotImplementedError


def install_limits(mass_kg, phase) -> tuple:
    """추정 무게, 설치 단계 → 관절 6개의 구동 토크 상한(N·m). 설계 토크를 넘지 않는다

    Args:
        mass_kg: J4·J5로 추정한 모니터 무게(kg). 모니터가 없으면 0.
        phase: "none"·"attached" 중 하나.

    Returns:
        관절 6개의 상한(N·m). none: J1·J6은 정격의 20%, J4·J5는 1.0. attached: J4·J5는 무게를 받는 정적 토크 × 1.35, 설계 토크 이하(J1·J6은 그대로).

    단위: kg, N·m. 근거: D06-5 설치 순서, D08 H-18.
    """
    raise NotImplementedError


def install_pinch(limit_nm, torque_estimate, q_command, q_encoder, limit_rad) -> tuple:
    """설치 상한, 토크 추정, 명령·엔코더 관절각, 임계 → 끼인 것 같은 관절 번호들

    Args:
        limit_nm: 관절 6개의 설치 상한(N·m).
        torque_estimate: 토크 추정 6개(N·m, 출력축 엔코더 오차로 읽음).
        q_command: 명령 관절각 6개(rad).
        q_encoder: 출력축 엔코더 관절각 6개(rad).
        limit_rad: 밀렸다고 볼 오차(rad, 값 확인 필요).

    Returns:
        설치 상한에 붙은 채 엔코더 오차가 임계를 넘는 관절 번호 튜플(TR-50). 감지된 모니터 무게로 설명되는 J4·J5 부하는 뺀다.

    단위: N·m, rad. 근거: D06-5 TR-50, D08 H-18.
    """
    raise NotImplementedError


def balance_advice(model, data, torque_estimate, mass_kg, tolerance) -> dict:
    """토크 추정, 추정 무게 → J2·J3마다 ok·tighten·loosen, 무게 범위 밖이면 out_of_range

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        torque_estimate: 토크 추정 6개(N·m, 출력축 엔코더 오차로 읽음).
        mass_kg: 손목 토크로 추정한 모니터 무게(kg).
        tolerance: 균형으로 볼 허용 오차(N·m, 값 확인 필요).

    Returns:
        J2·J3마다 ok·tighten·loosen, 무게 범위 밖이면 out_of_range.

    단위: N·m. 근거: D06-5 TR-01~04, R-16.
    """
    raise NotImplementedError


def torque_within_limit(model, data, q, mass_kg) -> bool:
    """관절각, 추정 무게 → 정적 토크가 6축 모두 한도 안인가

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        q: 관절각 6개(rad).
        mass_kg: 손목 토크로 추정한 모니터 무게(kg).

    Returns:
        정적 토크가 6축 모두 한도 안인가.

    단위: rad, kg, N·m. 근거: D08 H-01.
    """
    raise NotImplementedError


def brake_holds(model, data, q_encoder_before, q_encoder_after, limit_rad) -> bool:
    """브레이크를 건 채 모터 전류를 줄이기 전후 엔코더 → 버티는가 (J2·J3, 2026-12-09 확정)

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        q_encoder_before: 전류를 줄이기 전 엔코더 관절각 J2·J3(rad).
        q_encoder_after: 0.5 s 뒤 엔코더 관절각 J2·J3(rad).
        limit_rad: 버틴다고 볼 움직임 상한(rad, 0.05° ≈ 0.00087 rad, 값 확인 필요).

    Returns:
        버티는가. False면 S0에서 알림.

    단위: rad. 근거: R-19, D08 H-16.
    """
    raise NotImplementedError

