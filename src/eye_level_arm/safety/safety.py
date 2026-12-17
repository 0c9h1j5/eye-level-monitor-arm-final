"""제어 보드의 연결·전원·간격·관절 범위 감시."""
from __future__ import annotations

import math

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import Clearances

CONFIG = load_config()
SAFETY = CONFIG["safety"]
JOINT = CONFIG["joint"]


def link_alive(last_heartbeat_s, t, timeout_s=CONFIG["link"]["timeout_s"]) -> bool:
    """R-18. 마지막 수신 시각이 없거나 기한에 이르면 단절로 본다."""
    return last_heartbeat_s is not None and last_heartbeat_s <= t < last_heartbeat_s + timeout_s


def power_source(external: bool, reserve: bool) -> str:
    """R-19. PC 통신과 별개로 전원을 선택한다."""
    if external:
        return "external"
    return "reserve" if reserve else "none"


def working_limits(j2_deg, j3_deg, j5_deg) -> bool:
    """D06-3 평상시 J2·J3·J5 연동 조건. 검산점 사이는 다음 점의 상한을 쓴다(제안)."""
    return _working_limits(j2_deg, j3_deg, j5_deg, lambda degrees: degrees)


def _working_limits(j2, j3, j5, angle) -> bool:
    if not (angle(JOINT["j2_min_deg"]) <= j2 <= angle(JOINT["j2_max_deg"])
            and abs(j3) <= angle(JOINT["j3_limit_deg"])):
        return False
    if j2 < angle(JOINT["j2_back_deg"]) and j3 < angle(JOINT["j3_min_back_deg"]):
        return False
    cap = next(limit for end, limit in JOINT["j5_caps_deg"] if j3 <= angle(end))
    return angle(JOINT["j5_min_deg"]) <= j5 <= angle(cap)


def normal_goal(q_rad) -> bool:
    """정상 이동용 목표만 받는다. 휴식 전용 각도는 일반 계획에 넣을 수 없다."""
    if q_rad is None or len(q_rad) != 6 or not all(map(math.isfinite, q_rad)):
        return False
    j1, j2, j3, j4, j5, j6 = q_rad
    return (abs(j1) <= math.radians(JOINT["j1_limit_deg"])
            and abs(j4) <= math.radians(JOINT["j4_limit_deg"])
            and abs(j6) <= math.radians(JOINT["j6_limit_deg"])
            and _working_limits(j2, j3, j5, math.radians))


def gap_violation(clearance: Clearances, previous: Clearances, dt: float) -> bool:
    """R-08·10. 등감속 정지 거리와 감지 지연을 반영해 접근을 예측한다."""
    if not math.isfinite(dt) or dt <= 0:
        return True
    for now, before, limit in (
        (clearance.item_m, previous.item_m, SAFETY["item_gap_m"]),
        (clearance.person_m, previous.person_m, SAFETY["person_gap_m"]),
    ):
        if not math.isfinite(now) or not math.isfinite(before):
            return True
        closing = max(0, (before - now) / dt)
        if now - closing * SAFETY["early_detect_s"] < limit:
            return True
    return False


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


# 회귀 모델 전용. r7의 평상시 명령에는 working_limits를 쓴다.
J2_SOFT_LIMIT_RAD = JOINT["j2_soft_limit_rad"]


def j2_within_soft_limit(q_goal) -> bool:
    return abs(float(q_goal[1])) <= J2_SOFT_LIMIT_RAD


class LoopWatchdog:
    """R-21 제안. 주 루프가 멈추면 구동기에 정지·유지를 요청한다."""

    STAGES = ("safety", "stop", "fsm", "control")

    def __init__(self, timeout_s=SAFETY["loop_timeout_s"], response_s=SAFETY["response_s"], t0=0.0):
        self.timeout_s = timeout_s
        self.response_s = response_s
        self.restart(t0)

    def kick(self, t, stages_done) -> None:
        self.poll(t)
        if self.trip_time is None and tuple(stages_done) == self.STAGES:
            self.last_kick = t

    def poll(self, t) -> None:
        if self.trip_time is None and t > self.last_kick + self.timeout_s:
            self.trip_time = self.last_kick + self.timeout_s

    def hold_requested(self, t) -> bool:
        self.poll(t)
        return self.trip_time is not None and t >= self.trip_time + self.response_s

    def restart(self, t) -> None:
        """원인 확인과 새 승인을 받은 뒤 호출한다."""
        self.trip_time, self.last_kick = None, t
