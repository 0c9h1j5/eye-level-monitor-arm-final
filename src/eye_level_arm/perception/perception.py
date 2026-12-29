"""장면 값을 읽어 사람 상태를 만든다(10 Hz). 통합 실행에서 사람의 눈·손바닥·확인 입력은 **시뮬레이션 값**이다
(시험 대본이 준다). 실제 카메라 인식은 만들지 않았다. D06 인터페이스 ①②."""
from __future__ import annotations

from eye_level_arm.interfaces import PersonState


def read_person(model, data, inputs) -> PersonState:
    """장면(쓰지 않음), 시험 입력 → 사람 상태.

    inputs: dict(t, eye(m), gaze, palm, confirm). shoulder(y,z)가 없으면 어깨는 눈 아래 0.2 m, 좌우 0.2 m로 둔다(시뮬레이션 값).
    """
    eye = tuple(inputs["eye"])
    y, z = inputs.get("shoulder", (eye[1], eye[2] - 0.2))
    return PersonState(True, inputs["t"], eye, tuple(inputs["gaze"]),
                       (-0.2, y, z), (0.2, y, z),
                       bool(inputs.get("palm", False)), bool(inputs.get("confirm", False)), False)
