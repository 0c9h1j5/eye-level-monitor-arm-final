"""D06-5 전이표대로 상태를 바꾼다. D06-6 모듈 표대로 만든 틀(9일차).

기대기에서 출발하는 순서에 필요한 전이만 구현했다: TR-07, 09~19, 51~58과 숙이기 경고 TR-21, 모니터 잠금 TR-61~63(R-20), 이동 중 S3의 정지 전이. 나머지(S0·S3 나머지·S4·S6~S9에서의 전이, TR-08)는 10일차에 채운다.
"""
from __future__ import annotations

from eye_level_arm.interfaces import Command, Observation

PROPOSE_S = 10.0        # R-05 제안 대기
BRAKE_LEAD_S = 0.1      # 브레이크를 풀고 이동을 시작하기까지(TR-13)
RETREAT_S = 2.0         # 화면 후퇴 시간(2026-12-11 승인)
RELEASE = (True, True)  # J2·J3 브레이크 풀기
MOVING = ("S3", "S10")  # 팔이 움직이는 상태
LOCK_MSG = "모니터 잠금이 확인되지 않아 움직이지 않습니다. 안전 레버를 잠그세요"
LOCK_STOP_MSG = "모니터 잠금 신호가 사라져 멈췄습니다. 모니터와 안전 레버를 확인하세요"


class Fsm:
    """D06-5 전이표대로 상태를 바꾼다."""

    def __init__(self) -> None:
        """— → S0 설치·등록 상태

        단위: —. 근거: D06-5 상태.
        """
        self.state = "S0"
        self._lean_warned = False
        self._entered = 0.0     # 지금 S2·S10에 들어온 시각(s)
        self._lock_warned = False

    def step(self, obs: Observation) -> Command:
        """관측 → 상태 이름, 행동, 메시지

        Args:
            obs: 이번 걸음의 관측(Observation).

        Returns:
            상태 이름, 행동, 메시지.

        Raises:
            NotImplementedError: 아직 구현하지 않은 상태에서 부름.

        단위: s. 근거: D06-5 전이표, 우선순위.
        """
        if self.state not in ("S1", "S2", "S3", "S10", "S11"):
            raise NotImplementedError(self.state)
        lock_ok = obs.mount_lock == "locked"
        # 우선순위: 버튼 > 연결 끊김 > 잠금(움직이는 중만, R-20) > 엔코더 오차 > 간격 > 자리 비움
        for hit, stop in ((obs.button, "S9"), (not obs.link_ok, "S6"),
                          (not lock_ok and self.state in MOVING, "S11"),
                          (obs.encoder_fault, "S8"), (obs.gap_violation, "S7")):
            if hit:
                return self._to(stop, obs, "hold", LOCK_STOP_MSG if stop == "S11" else None)
        if self.state == "S3":
            raise NotImplementedError("S3: 정지 전이만 구현")
        if self.state == "S11":     # 잠금이 확인되고 새 손바닥 신호가 있어야 대기로(TR-63)
            if lock_ok and obs.person.palm_new:
                return self._to("S1", obs, "hold")
            return Command("S11", "hold")
        if self.state != "S1" and obs.events.absent:
            return self._to("S1", obs, "hold")
        if self.state == "S10":
            if obs.t - self._entered >= BRAKE_LEAD_S + RETREAT_S:
                return self._to("S1", obs, "hold")
            return Command("S10", "retreat", brake_release=RELEASE)
        # TR-21은 맞춤 제안과 손바닥 승인보다 앞선다. 같은 숙이기에는 한 번만 알린다.
        if obs.events.shoulder_forward:
            self.state = "S1"
            if self._lean_warned:
                return Command("S1", "hold")
            self._lean_warned = True
            return Command("S1", "hold", "자세가 불안정해요. 거북목·일자목이 될 수 있어요",
                           warning_sound=True)
        self._lean_warned = False
        if self.state in ("S1", "S2"):      # 잠금 미확인이면 움직이지 않는다(TR-61). 알림은 잠금이 풀린 때와 손바닥을 거절할 때
            if lock_ok:
                self._lock_warned = False
            else:
                refuse = obs.person.palm_new and (obs.at_recline or self.state == "S2")
                notify = refuse or not self._lock_warned
                self._lock_warned = True
                if self.state == "S2" and obs.t - self._entered >= PROPOSE_S:
                    return self._to("S1", obs, "hold")
                return Command(self.state, "hold", LOCK_MSG if notify else None)
        if obs.person.palm_new:
            if obs.at_recline:                  # 기대기 자리에서는 화면이 먼저 물러난다
                return self._to("S10", obs, "retreat", "화면이 먼저 물러납니다. 멈춘 뒤 일어나세요", RELEASE)
            if self.state == "S2":
                return self._to("S3", obs, "plan", brake_release=RELEASE)
        if self.state == "S1" and obs.events.posture_changed:
            return self._to("S2", obs, "hold", "맞출까요?")
        if self.state == "S2" and obs.t - self._entered >= PROPOSE_S:
            return self._to("S1", obs, "hold")
        return Command(self.state, "hold")

    def _to(self, state, obs, action, message=None, brake_release=None) -> Command:
        self.state, self._entered = state, obs.t
        return Command(state, action, message, brake_release)
