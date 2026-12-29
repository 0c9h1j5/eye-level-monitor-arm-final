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
    confirm: bool  # S8에서 사람이 원인을 확인한 입력(시뮬 입력값)
    item_removed: bool  # S4에서 물건을 치운 입력(시뮬 입력값)
    fist_new: bool = False  # 새로 보인 주먹 한 번(모의 입력, 카메라 인식 미구현)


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
    q_from: tuple[float, ...] | None = None  # 출발 관절각(rad). None이면 길 구간 판정을 하지 않는다
    waypoints: tuple[tuple[float, ...], ...] = ()  # 목표 전에 차례로 지날 자세(rad), 큰 접힘 연동 순서(D06-3)
    durations_s: tuple[float, ...] | None = None  # 구간마다 계획한 시간(s). 정지 토크 검사가 켜져 있으면 필요하다
    reason: str | None = None
    drop_mm: float = 0.0


@dataclass
class ReturnCheck:
    """정전 복귀 순서 하나를 한 출발 자세에서 계산한 결과(D06-4, safety_return_route)."""

    person_min_m: dict[str, float]  # 사람 자세(sit·recline·stand)별 팔·화면–사람 최소 거리(m)
    collisions: int  # 자기·책상 충돌 표본 수
    interlock_violations: int  # 큰 접힘 연동 위반 표본 수
    duration_s: float  # 받침 유지를 포함한 복귀 시간(s)


@dataclass(frozen=True)
class SelfCheck:
    drives_ok: bool
    reserve_ok: bool
    rest_contact: bool


@dataclass
class Observation:
    """제어 보드의 시계와 센서 판독. 정지와 휴식 도착은 별도로 확인한다."""

    t: float
    person: PersonState
    events: PostureEvents
    last_heartbeat_s: float | None
    button: bool  # 정지 입력(PC 정지 단축키·화면 정지, R-11). 이름은 기존 시험과 맞추려고 그대로 둔다
    encoder_fault: bool
    gap_violation: bool
    gap_recovered: bool
    plan: MovePlan | None
    aligned: bool
    at_recline: bool = False
    to_recline: bool = False
    checks: SelfCheck | None = None
    registered: bool = False
    external_power: bool = True
    reserve_power: bool = True
    reserve_ok: bool = True  # 용량 점검 결과. 당장 전력을 공급할 수 있는지와 구분한다.
    collision: bool = False
    stopped: bool = False
    at_rest: bool = False
    rest_supported: bool = False  # 쉬는 자세 받침 패드 접촉 스위치 신호(R-19, v14r. 실물 미검증)
    brake_shorted: bool = False  # J2·J3·J4 단락 제동 전환 확인(R-19)
    follow_off: bool = False  # 따라가기 끄기 입력(PC 단축키·화면 단추, R-25)
    posture_moving: bool = False  # 자세가 바뀌는 중(일어서기 시작 등)을 알아챔
    posture_held_s: float = 0.0  # 새 자세가 유지된 시간(s)
    move_toward_person: bool | None = None  # 목표 경로에서 사람–화면 거리가 줄어드는지. None은 판정 불가(다가감으로 본다)
    person_closing: bool = False  # 이동 중 사람이 다시 앉거나 화면 쪽으로 옴
    q_now: tuple[float, ...] | None = None  # 현재 엔코더 관절각 6개(rad). 없으면 이동을 승인하지 않는다
    reserve_wait_s: float | None = None  # 보조전원 감시가 추정한, 막혀 버틸 수 있는 남은 시간(s). 없으면 설정값만 쓴다
    stop_input_ok: bool = True  # PC 생존 신호에 실린 정지 입력 장치 상태. 거짓이면 정지 입력이 죽은 것으로 보고 멈춘다
    finishing: bool = False  # 정상 완료 뒤 잔여 이동 중
    same_standing_target: bool = False  # 등록한 서기 목표와 보정 목표가 동일함


@dataclass(frozen=True)
class Command:
    state: str
    action: str
    message: str | None = None
    warning_sound: bool = False
    power: str = "external"  # external, reserve, off, none
    stop_by_s: float | None = None
    rest_deg: tuple[float | None, ...] | None = None
    remaining_s: float | None = None  # 정전 하강에 남은 시간. 안전모드 속도는 미확인.
    speed_scale: float | None = None  # 이 이동의 속도 비율(운전 하한 밖에서 되돌릴 때)
    target: str | None = None  # 계획 목표: "stored" 저장된 선 눈높이, "measured" 실제 눈(R-25)
    finish_move: bool = False  # 맞춤이 정상으로 끝났을 때만 남은 명령을 마친다
