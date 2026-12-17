"""간격·고장 감시. 매 걸음 돈다. D06-6 모듈 표대로 만든 빈 틀(9일차). 내용은 10일차에 채운다."""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco
    import numpy as np

    from eye_level_arm.interfaces import Clearances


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
    """상태, 관절 속도, 속도 0이 이어진 시간, S0 탐침 요청 → J2·J3 풀기(True)·걸기(False) 2개 (2026-12-09 확정: J4·J5에는 브레이크 없음)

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



J2_SOFT_LIMIT_RAD = 1.0382      # |J2| 소프트 한계(59.4845°): J1 기둥–위팔 틈 25 mm 경계 59.4898°를 소수 넷째 자리 내림. models/exterior_v4/overrides.json:j2_soft_limit.rad와 같은 값(시험이 확인)


def j2_within_soft_limit(q_goal) -> bool:
    """이동 목표(관절각 6개, rad)의 J2가 소프트 한계 안인가. 이동 목표와 길(경유점 포함)에만 쓴다.

    숙이기(R-13)·고개 내밀기(R-06)는 화면을 옮기지 않는 경고 자세라 이동 목표가 아니므로 이 검사 대상이 아니다.
    관절 범위(±100°)와 구동 한계는 그대로고, 이 검사는 명령에 거는 한계다. 단위: rad. 근거: D06-3 끼임 25 mm, `scripts/check_j2_soft_limit.py`.
    """
    return abs(float(q_goal[1])) <= J2_SOFT_LIMIT_RAD


LOCK_SIGNAL_TIMEOUT_S = 0.1     # 잠금 신호가 이 시간 넘게 안 오면 "unknown"(제안값, 확인 필요)


def lock_state(closed, last_valid_s, t, timeout_s=LOCK_SIGNAL_TIMEOUT_S) -> str:
    """VESA 퀵릴리즈 잠금 센서 판독 → "locked" | "unlocked" | "unknown"

    Args:
        closed: 마지막 유효 판독에서 잠금 접점이 닫혔는가. 판독 불가면 None.
        last_valid_s: 마지막 유효 판독 시각(s). 한 번도 없으면 None.
        t: 지금 시각(s).
        timeout_s: 유효 판독이 이 시간 넘게 없으면 신호 상실(s).

    Returns:
        잠김이 확인됐을 때만 "locked". 판독이 없거나 오래됐으면 "unknown"이고 움직이면 안 된다(R-20).

    단위: s. 근거: R-20, D08 H-21. 접점이 열린 것과 단선을 가르는 회로(저항 종단·2접점)는 미설계다.
    """
    if closed is None or last_valid_s is None or t - last_valid_s > timeout_s:
        return "unknown"
    return "locked" if closed else "unlocked"


class LoopWatchdog:
    """제어 루프 멈춤 감시 논리 모델(R-21). 실제 ESP32-S3 하드웨어 watchdog이 아니라 그 논리를 시뮬레이션하는 모델이다.

    규칙: 한 걸음의 네 단계(안전 감시 → 정지 적용 → 상태 기계 → 제어)가 모두 끝난 걸음만 `kick`으로 인정한다.
    타이머 인터럽트처럼 주 루프와 따로 도는 곳에서 먹이를 주면 주 루프가 멈춰도 못 알아채므로 그렇게 쓰지 않는다.
    `timeout_s` 동안 인정된 kick이 없으면 걸리고(latched), 그 `pin_delay_s` 뒤 드라이버 enable이 차단된다.
    한 번 걸리면 `restart()` 없이는 풀리지 않는다(루프가 되살아나도 저절로 움직이지 않음).
    단위: s. 근거: R-21, D08 H-24. timeout_s·pin_delay_s는 제안값(확인 필요).
    """

    STAGES = ("safety", "stop", "fsm", "control")

    def __init__(self, timeout_s=0.05, pin_delay_s=0.01, t0=0.0) -> None:
        self.timeout_s, self.pin_delay_s = timeout_s, pin_delay_s
        self.last_kick = t0
        self.trip_time = None       # 걸린 시각(s). 안 걸렸으면 None

    def kick(self, t, stages_done) -> None:
        """한 걸음이 끝났을 때 부른다. 네 단계가 순서대로 다 끝난 때만 인정한다."""
        if self.trip_time is None and tuple(stages_done) == self.STAGES:
            self.last_kick = t

    def poll(self, t) -> None:
        """독립 타이머가 부른다(주 루프와 무관)."""
        if self.trip_time is None and t - self.last_kick > self.timeout_s:
            self.trip_time = self.last_kick + self.timeout_s

    def driver_enable(self, t) -> bool:
        """t 시각의 드라이버 enable 핀(True = 구동 허용)."""
        self.poll(t)
        return self.trip_time is None or t < self.trip_time + self.pin_delay_s

    def restart(self, t) -> None:
        """사람이 확인한 뒤 다시 켠다(새 손바닥 신호 뒤, R-12와 같은 취지)."""
        self.trip_time, self.last_kick = None, t
