"""자세 변화·고개 내밂·자리 비움을 시간으로 판단한다(D06-6). PostureMonitor는 빈 틀이다: 통합 실행은 카메라 인식 대신 시험 대본의 자세 입력을 쓴다. LeanDetector(숙임)는 구현돼 있다."""
from __future__ import annotations

from typing import TYPE_CHECKING

from eye_level_arm.config import load_config

if TYPE_CHECKING:
    from eye_level_arm.interfaces import PersonState, PostureEvents

POSTURE = load_config()["posture"]


class PostureMonitor:
    """자세 변화·고개 내밂·자리 비움을 시간으로 판단한다."""

    def __init__(self, reference) -> None:
        """기준 어깨·눈 → 객체

        Args:
            reference: 기준 자세의 사람 상태(PersonState, m).

        단위: m. 근거: D03 ②③.
        """
        raise NotImplementedError

    def update(self, person, t) -> PostureEvents:
        """사람 상태, 시각 → 자세 변화·고개 내밂·자리 비움

        Args:
            person: 지금 사람 상태(PersonState, m).
            t: 시각 또는 경과 시간(s).

        Returns:
            자세 변화·고개 내밂·자리 비움.

        단위: m, s. 근거: R-04, R-06, D06-5.
        """
        raise NotImplementedError

    def set_reference(self, person) -> None:
        """도착한 때의 사람 상태 → 기준 자세 교체, 억제 해제

        Args:
            person: 지금 사람 상태(PersonState, m).

        단위: m. 근거: D06-5 TR-14.
        """
        raise NotImplementedError

    def suppress(self, person) -> None:
        """무응답·시간 초과 때의 어깨 → 30 mm 안에서는 다시 묻지 않음

        Args:
            person: 지금 사람 상태(PersonState, m).

        단위: m. 근거: D06-5(같은 자세).
        """
        raise NotImplementedError


class LeanDetector:
    """R-13. 등록한 앉기 어깨 가운데의 월드 y(m)와 높이 z(m)는 맞춤 뒤에도 바꾸지 않는다.

    앉은 상태에서만 판정한다: 어깨 가운데 높이가 등록한 앉은 높이보다 SEATED_Z_ABOVE 넘게 높으면(서 있음)
    80 mm 앞으로 나와도 숙이기로 보지 않고 3 s 시간도 처음부터 다시 센다. 아래쪽 제한은 없다(숙이거나 젖힌 경우는 앞으로 나온 뒤에만 경고).
    """

    FORWARD_M = POSTURE["lean_forward_m"]
    HOLD_S = POSTURE["lean_hold_s"]
    # 제안값(실측 전, 확인 필요): 등록한 앉은 높이보다 150 mm 넘게 높으면 서 있다고 본다. 요구사항이 정한 값이 아니다(D03 R-13 비고).
    # 장면 keyframe 어깨 높이는 sit 1.00 m, lean 0.95 m, stand 1.36 m(+360 mm), recline 0.715 m. 아래쪽 제한은 두지 않는다.
    SEATED_Z_ABOVE = POSTURE["seated_z_above_m"]

    def __init__(self, seated: PersonState) -> None:
        self._limit = (seated.shoulder_l[1] + seated.shoulder_r[1]) / 2 + self.FORWARD_M
        self._seated_z = (seated.shoulder_l[2] + seated.shoulder_r[2]) / 2
        self._since = None

    def update(self, person: PersonState, t: float) -> bool:
        """10 Hz 관측에서 앉은 높이 기준 위로 150 mm 이내에서 80 mm 초과가 3 s 이어지는 동안 True."""
        y = (person.shoulder_l[1] + person.shoulder_r[1]) / 2
        z = (person.shoulder_l[2] + person.shoulder_r[2]) / 2
        seated = z - self._seated_z <= self.SEATED_Z_ABOVE + 1e-9
        if not person.face_visible or y <= self._limit or not seated:
            self._since = None
            return False
        if self._since is None:
            self._since = t
        return t - self._since >= self.HOLD_S - 1e-9
