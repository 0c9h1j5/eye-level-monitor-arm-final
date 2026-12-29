"""10 Hz 사람 상태에서 자세·숙임·부재를 판정한다."""
from __future__ import annotations

import math

from eye_level_arm.config import load_config

from eye_level_arm.interfaces import PersonState, PostureEvents

POSTURE = load_config()["posture"]


def center(p):
    return tuple((a + b) / 2 for a, b in zip(p.shoulder_l, p.shoulder_r))


class PostureMonitor:
    """맞춤 기준은 도착 때, 숙임 기준은 최초 등록 때 정한다."""

    def __init__(self, reference: PersonState):
        self.lean = LeanDetector(reference)
        self.set_reference(reference)

    def set_reference(self, person):
        self.reference = center(person)
        self.eye_y = person.eye[1]
        self.suppressed = None
        self.changed_since = self.head_since = None

    def suppress(self, person):
        self.suppressed = center(person)
        self.changed_since = None

    def update(self, person, t) -> PostureEvents:
        lean = self.lean.update(person, t)
        if not person.face_visible:
            self.changed_since = self.head_since = None
            return PostureEvents(False, False, t - person.last_seen_s > POSTURE["absent_s"], False)
        here = center(person)
        same = POSTURE["same_m"] + 1e-9
        if self.suppressed and math.dist(here, self.suppressed) > same:
            self.suppressed = None
        changed = (abs(here[1] - self.reference[1]) > POSTURE["change_y_m"] + 1e-9 or
                   abs(here[2] - self.reference[2]) > POSTURE["change_z_m"] + 1e-9)
        head = (math.dist(here, self.reference) <= same and
                person.eye[1] - self.eye_y > POSTURE["head_m"] + 1e-9)
        if not changed or self.suppressed or self.lean.candidate(person):
            self.changed_since = None
        elif self.changed_since is None:
            self.changed_since = t
        if not head:
            self.head_since = None
        elif self.head_since is None:
            self.head_since = t
        return PostureEvents(
            self.changed_since is not None and t - self.changed_since >= POSTURE["change_s"] - 1e-9,
            self.head_since is not None and t - self.head_since >= POSTURE["head_s"] - 1e-9,
            False, lean)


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

    def candidate(self, person):
        y = (person.shoulder_l[1] + person.shoulder_r[1]) / 2
        z = (person.shoulder_l[2] + person.shoulder_r[2]) / 2
        seated = z - self._seated_z <= self.SEATED_Z_ABOVE + 1e-9
        return person.face_visible and y > self._limit + 1e-9 and seated

    def update(self, person: PersonState, t: float) -> bool:
        """10 Hz 관측에서 앉은 높이 기준 위로 150 mm 이내에서 80 mm 초과가 3 s 이어지는 동안 True."""
        if not self.candidate(person):
            self._since = None
            return False
        if self._since is None:
            self._since = t
        return t - self._since >= self.HOLD_S - 1e-9
