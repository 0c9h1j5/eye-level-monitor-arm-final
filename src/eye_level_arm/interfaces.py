"""모듈 사이에 주고받는 값의 형식(D06-6). 단위는 m·rad·s, 오차는 mm."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PersonState:
    """D06 인터페이스 ①②."""

    face_visible: bool
    last_seen_s: float
    eye: tuple[float, float, float]
    gaze: tuple[float, float, float]
    shoulder_l: tuple[float, float, float]
    shoulder_r: tuple[float, float, float]
    palm_new: bool
    button_pressed: bool
    confirm: bool  # S8에서 사람이 원인을 확인한 입력(시뮬 입력값)
    item_removed: bool  # S4에서 물건을 치운 입력(시뮬 입력값)


@dataclass
class PostureEvents:
    posture_changed: bool
    head_forward: bool
    absent: bool
    shoulder_forward: bool  # LeanDetector: 앉은 상태에서 등록한 앉기보다 앞으로 80 mm 초과 3 s(R-13)


@dataclass
class Clearances:
    item_m: float
    person_m: float


@dataclass
class MovePlan:
    result: str  # "ok" | "no_solution" | "torque" | "blocked"
    q_goal: tuple[float, ...] | None
    blocked_item: str | None = None


@dataclass
class Observation:
    """Fsm.step 입력. 시간 판단에 쓰는 t는 시뮬 시각 s."""

    t: float
    person: PersonState
    events: PostureEvents
    balanced: bool  # S0 균형 완료
    balance: str  # "ok" | "tighten" | "loosen" | "out_of_range"
    link_ok: bool  # PC 신호가 제한 시간 안에 왔는가
    button: bool
    encoder_fault: bool
    gap_violation: bool
    gap_recovered: bool
    plan: MovePlan | None
    aligned: bool  # R-01·02·14 안으로 들어와 1 s 유지
    monitor: str = "none"  # S0: "none" | "reading" | "attached" (J4·J5 토크로 읽은 모니터, TR-48·49)
    pinched: bool = False  # S0: 설치 상한에 붙은 채 밀림(손·모니터 끼임 의심, TR-50)
    at_recline: bool = False  # 화면이 기대기 자리에 있음(TR-51·52). 판정 방법은 확인 필요
    # VESA 퀵릴리즈 잠금 감지(R-20): "locked" | "unlocked" | "unknown"(신호 상실·판독 불가, safety.lock_state가 만든다).
    # 기본값 "locked"는 이 필드가 없던 기존 시험 때문에 둔 것이다. 실제 입력 쪽은 센서 값을 늘 채워야 하고 못 읽으면 "unknown"이다.
    mount_lock: str = "locked"


@dataclass
class Command:
    state: str  # "S0" | "S1" | "S2" | "S3" | "S4" | "S6" | "S7" | "S8" | "S9" | "S10" | "S11"(정지: 잠금 미확인)
    action: str  # "none" | "plan" | "move" | "hold" | "retreat"
    message: str | None = None
    brake_release: tuple[bool, bool] | None = None  # J2·J3 풀기(True). 2026-12-09 확정(J4·J5는 브레이크 없음)
    torque_limit: tuple[float, ...] | None = None  # S0 설치 중 관절 6개 구동 상한(N·m), 설계 토크 이하
    warning_sound: bool = False  # R-17 PC 경고음 요청
