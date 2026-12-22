"""D06-5. 보드의 정지·하강 판단이 PC의 맞춤 승인보다 우선한다."""
from __future__ import annotations

from eye_level_arm.config import load_config
from eye_level_arm.control.install import ready
from eye_level_arm.interfaces import Command, Observation
from eye_level_arm.safety.safety import link_alive, normal_goal, normal_route, power_source

CONFIG = load_config()
MOTION = CONFIG["motion"]
STOP_S = CONFIG["safety"]["stop_within_s"]
DESCENT_S = CONFIG["power"]["descent_s"]
FOLLOW_HOLD_S = CONFIG["follow"]["approach_hold_s"]
REST = tuple(CONFIG["rest"].get(f"j{axis}_deg") for axis in range(1, 7))


class Fsm:
    def __init__(self) -> None:
        self.state = "S0"
        self._entered = 0.0
        self._lean_warned = False
        self._stop_by = None
        self._button_latched = False
        self._button_pressed = False
        self._stopped = False
        self._connected = False
        self._resume = "S1"
        self._registered = False
        self._recline_move = False
        self._obstacle_stop = False
        self._obstacle_cleared = False
        self._waiting_stop = False
        self._descending_since = None
        self._elapsed = 0.0
        self._stop_late = False
        self._landing_reported = False
        self._stop_checked = False
        # 따라가기(R-25): 켜짐, 끄기 입력이 들어온 관측에서 켜져 있었는지, 자세 변화 대기, 멀어지는 이동, 선 뒤 보정, 기대기 출발
        self._follow = False
        self._follow_was = False
        self._follow_pending = False
        self._follow_away = False
        self._follow_correct = False
        self._follow_from_recline = False

    def _to(self, state, obs, action="hold", message=None, **kw) -> Command:
        self.state, self._entered = state, obs.t
        return Command(state, action, message, **kw)

    def step(self, obs: Observation) -> Command:
        source = power_source(obs.external_power, obs.reserve_power)
        if self.state == "off":
            return Command("off", "power_off", power="off")
        if source == "none" or self.state == "unpowered":
            return self._to("unpowered", obs, "unpowered", "전원 상실로 낙하 위험", power="none")

        connected = link_alive(obs.last_heartbeat_s, obs.t)
        was_connected, self._connected = self._connected, connected
        was_pressed, self._button_pressed = self._button_pressed, obs.button
        was_stopped, self._stopped = self._stopped, obs.stopped
        outage = source == "reserve" or self.state == "outage"
        # 제거 확인과 손바닥이 같은 관측이면 제거 이후의 새 신호를 기다린다.
        obstacle_ready = not self._obstacle_stop or self._obstacle_cleared
        # 정지 입력 해제·제거 확인과 같은 관측의 손바닥은 받지 않는다(R-08·R-12).
        approved = (connected and was_connected and obs.person.palm_new and not obs.button
                    and not was_pressed and obstacle_ready)
        if outage or self.state == "S6":
            # 하강 재승인은 정지 확인이나 정지 입력 해제와 다른 관측에서 받는다.
            approved = approved and was_stopped and obs.stopped and not was_pressed
        if obs.button:
            self._button_latched = True
        elif approved:
            self._button_latched = False
        # 따라가기는 끄기 입력·정지 입력·연결 끊김·정전에서 꺼지고 새 손바닥으로만 다시 켜진다(R-25).
        self._follow_was = self._follow
        if obs.follow_off or obs.button or not connected or outage:
            self._follow_off()
        if obs.gap_violation or obs.collision:
            self._obstacle_stop = True
            self._obstacle_cleared = False
        elif self._obstacle_stop and obs.gap_recovered:
            self._obstacle_cleared = True

        # 정전은 진행 중인 안전모드보다 우선한다. 복전만으로 맞춤을 재개하지 않는다.
        if outage:
            return self._emergency(obs, "outage", source, approved)
        if self.state == "S0":
            self._resume = "S0"
        if obs.button and self.state != "S6":
            if self.state != "S9":
                self._stop_by = obs.t + STOP_S
            return self._to("S9", obs, stop_by_s=self._stop_by)
        if not connected and self._resume == "S0":
            return self._to("S0", obs, message="PC 연결과 자기 점검을 기다립니다")
        if not connected or self.state == "S6":
            return self._emergency(obs, "S6", source, approved)
        if obs.encoder_fault:
            return self._to("S8", obs, message="관절 위치를 확인하세요")
        if obs.gap_violation or obs.collision:
            return self._to("S7", obs, message="이동 경로를 확인하세요", warning_sound=True)
        if self.state in ("S7", "S8", "S9"):
            cleared = {"S7": self._obstacle_cleared if self._obstacle_stop else True,
                       "S8": obs.person.confirm, "S9": True}
            if (cleared[self.state] and not self._button_latched and approved
                    and (not self._obstacle_stop or obs.stopped)):
                self._obstacle_stop = False
                self._obstacle_cleared = False
                return self._to(self._resume, obs)
            return Command(self.state, "hold")
        if self._obstacle_stop:
            return self._to("S7", obs, message="이동 경로를 확인하세요", warning_sound=True)
        if self.state == "S0":
            if self._button_latched or not ready(obs.checks):
                return Command("S0", "hold", "구동 통신·예비 전원·휴식 접촉을 확인하세요")
            self._resume = "S1"
            return self._to("S1", obs)
        return self._normal(obs)

    def _emergency(self, obs, state, source, approved):
        """정지 확인 전에는 하강하지 않는다. 막힌 구간만 기한에서 뺀다(D06-5, 명세 decision_fsm 5)."""
        outage = state == "outage"
        blocked = self._button_latched or obs.encoder_fault or obs.gap_violation or obs.collision
        if self.state != state:
            self._descending_since = None
            self._elapsed = 0.0
            self._stop_late = False
            self._landing_reported = outage and (obs.rest_supported or obs.brake_shorted)
            last = obs.last_heartbeat_s
            self._stop_by = obs.t + STOP_S if outage else (obs.t if last is None else last) + STOP_S
            self._waiting_stop = True
            self._stop_checked = False
            return self._to(state, obs, power=source, stop_by_s=self._stop_by,
                            message="하강 경로와 정지 원인을 확인하세요" if blocked else None,
                            warning_sound=blocked)

        if self._descending_since is not None:
            self._elapsed += obs.t - self._descending_since
            self._descending_since = None
        elapsed = round(self._elapsed, 6)  # 마이크로초 단위로 비교해 누적 오차를 없앤다
        if outage and (obs.rest_supported or obs.brake_shorted):
            self._landing_reported = True  # 정지 대기·막힘·재승인 대기 중의 보고도 이력으로 남긴다
        if blocked:
            self._waiting_stop = True
            self._stop_checked = False
            if outage:
                self._stop_by = obs.t + STOP_S  # 막힘이 풀린 뒤 정지 대기는 마지막 막힘부터 다시 잰다
            return Command(state, "hold", "하강 중단. 정지 원인을 확인하세요", True, power=source)
        now = round(obs.t, 6)
        stop_by = None if self._stop_by is None else round(self._stop_by, 6)
        if self._waiting_stop and not obs.stopped:
            late = stop_by is not None and now >= stop_by
            self._stop_late = self._stop_late or (outage and late)
            return Command(state, "hold", "정지 기한 초과" if late else None, late,
                           power=source, stop_by_s=self._stop_by)
        # 첫 정지 관측에서 한 번만 기한 초과를 본다(재승인 대기 시간은 정지 지연이 아니다).
        first_stop_late = (outage and self._waiting_stop and not self._stop_checked
                           and stop_by is not None and now > stop_by)
        self._stop_checked = self._stop_checked or self._waiting_stop
        self._stop_late = self._stop_late or first_stop_late
        if self._obstacle_stop:
            if not (self._obstacle_cleared and obs.stopped and approved):
                return Command(state, "hold", "정지 기한 초과" if first_stop_late else None,
                               first_stop_late, power=source)
            self._obstacle_stop = False
            self._obstacle_cleared = False
        self._waiting_stop = False

        remaining = max(0.0, round(DESCENT_S - elapsed, 6)) if outage else None
        if outage:
            if obs.at_rest and (obs.rest_supported or obs.brake_shorted):
                self._landing_reported = True
            conflict = (not obs.at_rest) and (self._landing_reported or obs.rest_supported or obs.brake_shorted)
            if conflict:
                # 단락·지지가 보고된 뒤나 도착 없이 보고되면 다시 내려가지 않는다. 자동으로 풀지 않는다.
                self._landing_reported = True
                self._descending_since = obs.t
                return Command(state, "hold", "복귀 신호 불일치", True, power=source)
        if obs.at_rest:
            if outage:
                self._descending_since = obs.t  # 도착 뒤 확인을 기다리는 동안에도 기한 시간은 흐른다
                if obs.stopped and obs.rest_supported and obs.brake_shorted:
                    late = elapsed > DESCENT_S or self._stop_late
                    # 네 확인이 한 관측에서 모두 참이면 남은 기한을 기다리지 않고 차단한다(모의 명령).
                    return self._to("off", obs, "power_off", "복귀 확인 지연" if late else None,
                                    warning_sound=late, power="off")
                if remaining == 0:
                    missing = [name for ok, name in ((obs.stopped, "정지"), (obs.rest_supported, "받침 지지"),
                                                     (obs.brake_shorted, "단락 전환")) if not ok]
                    return Command(state, "hold", "확인 대기: " + "·".join(missing), True, power=source)
                return Command(state, "hold", "정지 기한 초과" if first_stop_late else None,
                               first_stop_late, power=source)
            if obs.stopped and approved:
                return self._to("S1", obs)
            return Command(state, "hold", power=source)
        if outage and remaining == 0:
            self._descending_since = obs.t  # 기한이 지난 뒤에도 지연 시간을 센다
            return Command(state, "hold", "휴식 자세 도착 미확인", True, power=source)
        self._descending_since = obs.t
        return Command(state, "descend", "정지 기한 초과" if first_stop_late else None, first_stop_late,
                       power=source, rest_deg=REST, remaining_s=remaining)

    def _normal(self, obs):
        if self.state == "S3":
            self._recline_move = self._recline_move or obs.to_recline
        # R-23: 용량이 부족하면 모든 이동(맞춤·기대기·후퇴)을 승인·실행 전·진행 중에 멈춘다.
        if not obs.reserve_ok and self.state in ("S3", "S10"):
            return self._low_reserve(obs)
        if obs.events.absent:
            self._follow_off()
            return self._to("S1", obs)
        if obs.follow_off and self._follow_was and self.state in ("S1", "S2", "S3"):
            return self._to("S1", obs, message="따라가기를 껐습니다")
        if obs.events.shoulder_forward:
            self._follow_pending = False
            self.state = "S1"
            if self._lean_warned:
                return Command("S1", "hold")
            self._lean_warned = True
            return Command("S1", "hold", "자세가 불안정해요. 거북목·일자목이 될 수 있어요",
                           warning_sound=True)
        self._lean_warned = False
        if not self._registered:
            if obs.registered:
                self._registered = True
                return self._to("S2", obs, message="맞출까요?")
            return Command("S1", "hold")
        if self.state == "S10":
            if obs.t >= self._entered + MOTION["retreat_s"]:
                return self._to("S1", obs)
            return Command("S10", "retreat")
        if self.state == "S3":
            if self._follow and obs.person_closing:
                # 이동 중 사람이 되돌아오면 멈추고, 새 자세가 유지된 뒤 다가가는 이동으로 다시 계획한다.
                self._follow_pending, self._follow_away, self._follow_correct = True, False, False
                return self._to("S1", obs)
            if obs.aligned:
                self._follow_correct = False
                return self._to("S1", obs)
            if self._follow_correct and obs.posture_held_s >= FOLLOW_HOLD_S and not obs.posture_moving:
                self._follow_correct = False
                return Command("S3", "plan", target="measured")
            if obs.plan is None:
                return Command("S3", "hold")
            if obs.plan.result != "ok" or not self._plan_safe(obs.plan):
                blocked = obs.plan.result == "blocked"
                if blocked and self._follow and self._follow_away and self._follow_from_recline:
                    # 기대기에서 바로 서기로 갈 길이 막히면 후퇴가 대안이다.
                    self._follow_away = self._follow_correct = False
                    return self._to("S10", obs, "retreat", "바로 갈 길이 막혀 화면이 먼저 물러납니다")
                if blocked:  # 막힌 경로는 제거 확인 뒤에만 다시 승인받는다
                    self._obstacle_stop, self._obstacle_cleared = True, False
                return self._to("S7", obs, message="안전한 이동 경로를 확인할 수 없습니다",
                                warning_sound=blocked)
            return Command("S3", "move")
        if self._follow and self.state in ("S1", "S2"):
            started = self._follow_start(obs)
            if started is not None:
                return started
        if self.state == "S2" and obs.t >= self._entered + MOTION["proposal_s"]:
            return self._to("S1", obs)
        if obs.person.palm_new:
            if not obs.reserve_ok and (self.state == "S2" or obs.at_recline):
                return self._low_reserve(obs)
            if obs.at_recline:
                return self._to("S10", obs, "retreat", "화면이 먼저 물러납니다. 멈춘 뒤 일어나세요")
            if self.state == "S2":
                self._recline_move = obs.to_recline
                self._follow = True
                return self._to("S3", obs, "plan")
        if self.state == "S1" and obs.events.posture_changed and not self._follow:
            return self._to("S2", obs, message="맞출까요?")
        return Command(self.state, "hold")

    def _follow_off(self) -> None:
        self._follow = self._follow_pending = self._follow_away = self._follow_correct = False

    def _follow_start(self, obs):
        """따라가기 출발(명세 decision_fsm 14). 멀어지는 이동은 바로, 다가가는 이동·판정 불가는 새 자세 1 s 유지 뒤."""
        if obs.posture_moving or obs.events.posture_changed:
            self._follow_pending = True
        if not self._follow_pending:
            return None
        away = obs.move_toward_person is False
        if not away and (obs.posture_moving or obs.posture_held_s < FOLLOW_HOLD_S):
            return None
        self._follow_pending = False
        if not obs.reserve_ok:
            return self._low_reserve(obs)
        self._follow_away = self._follow_correct = away
        self._follow_from_recline = obs.at_recline
        self._recline_move = obs.to_recline
        return self._to("S3", obs, "plan", target="stored" if away else "measured")

    @staticmethod
    def _plan_safe(plan) -> bool:
        """목표와 지날 자세가 정상 범위·J3 운전 상한·큰 접힘 연동을 지키고, 출발 자세가 있으면 길 전체도 지키는지(D06-3, D08 H-04)."""
        points = (*plan.waypoints, plan.q_goal)
        if not all(normal_goal(q) for q in points):
            return False
        return plan.q_from is None or normal_route(plan.q_from, points)

    def _low_reserve(self, obs) -> Command:
        return self._to("S1", obs, message="예비 전원 용량을 확인하세요", warning_sound=True)
