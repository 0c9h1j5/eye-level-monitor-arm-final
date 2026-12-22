"""D06-5. 보드의 정지·하강 판단이 PC의 맞춤 승인보다 우선한다."""
from __future__ import annotations

from eye_level_arm.config import load_config
from eye_level_arm.control.install import ready
from eye_level_arm.interfaces import Command, Observation
import math

from eye_level_arm.control.motion import stop_checked_duration, trapezoid_duration
from eye_level_arm.safety.safety import (link_alive, normal_goal, normal_route, power_source, recovery_segment_ok,
                                         six_axis_ok, six_axis_segment_ok)

CONFIG = load_config()
MOTION = CONFIG["motion"]
STOP_S = CONFIG["safety"]["stop_within_s"]
DESCENT_S = CONFIG["power"]["descent_s"]
FOLLOW_HOLD_S = CONFIG["follow"]["approach_hold_s"]
REST = tuple(CONFIG["rest"].get(f"j{axis}_deg") for axis in range(1, 7))
# 쉬는 자세 명령: J1은 돌아간 채 안착해도 된다(받침 패드가 기둥과 함께 돈다). None은 "지금 각도 유지"다(명세 decision_fsm 19).
REST_CMD = (None, *REST[1:])
BLOCK_WAIT_S = CONFIG["power"]["block_wait_s"]
RESUME_CLEAR_S = CONFIG["power"]["resume_clear_s"]
START_MATCH_RAD = math.radians(MOTION["start_match_deg"])
RECOVERY_SCALE = CONFIG["joint"]["recovery_speed_scale"]
STOP_STATES = ("S6", "S7", "S8", "S9", "outage")


def _finite_pose(q) -> bool:
    try:
        return q is not None and len(q) == 6 and all(math.isfinite(float(v)) for v in q)
    except (TypeError, ValueError):
        return False


def _snapshot(plan):
    """승인한 계획의 불변 사본. 승인 뒤 같은 객체의 값이 바뀌면 다른 계획으로 본다(명세 decision_fsm 9)."""
    def tup(v):
        return None if v is None else tuple(tuple(map(float, x)) if isinstance(x, (tuple, list)) else float(x) for x in v)
    return (plan.result, tup(plan.q_goal), tup(plan.q_from), tuple(tup(w) for w in plan.waypoints), tup(plan.durations_s))


class Track:
    """매 관측에서 분기보다 먼저 갱신하는 이력(명세 decision_fsm 26). 모든 분기가 이 값만 보고 판단한다.

    - 정지: 정지 요청이 있었는지, 기한, 요청 뒤 처음 정지를 확인한 시각(그 뒤 관측의 승인만 받는다).
    - 정전 한 번의 이력: 첫 관측부터 본 받침 접촉·단락 응답의 값과 상승, 단락 명령 시각, 고착 의심,
      막힘이 처음 시작된 시각·마지막으로 막힌 시각, 막힘 뒤 버티는 데 쓴 시간(해제 확인·재정지 포함).
    """

    def __init__(self):
        self.t_prev = None
        self.stop_pending = False
        self.stop_by = None
        self.stop_confirmed_t = None
        self.new_outage()

    def new_outage(self):
        self.first = True
        self.stuck = False
        self.contact_low = False
        self.contact_rise = False
        self.short_cmd_t = None
        self.brake_low_after_cmd = False
        self.brake_rise = False
        self.block_first_t = None
        self.last_block_t = None
        self.wait_used = 0.0
        self.holding = False

    def request_stop(self, t, by):
        if not self.stop_pending:
            self.stop_pending, self.stop_by, self.stop_confirmed_t = True, by, None

    def stop_done_before(self, t) -> bool:
        """정지 요청 뒤 실제 정지가 확인됐고, 그 확인이 이번 관측보다 앞섰는지."""
        return not self.stop_pending and (self.stop_confirmed_t is None or self.stop_confirmed_t < t)

    def observe(self, obs, outage, blocked):
        dt = 0.0 if self.t_prev is None else max(0.0, obs.t - self.t_prev)
        self.t_prev = obs.t
        if self.stop_pending and obs.stopped:
            self.stop_pending, self.stop_confirmed_t = False, obs.t
        if not outage:
            return
        signal = obs.rest_supported or obs.brake_shorted
        if self.first or (signal and not obs.at_rest):
            self.stuck = self.stuck or signal          # 첫 관측부터 켜졌거나 도착 전에 켜지면 고착 의심
        if not obs.rest_supported:
            self.contact_low = True
        elif self.contact_low and obs.at_rest:
            self.contact_rise = True                    # 꺼져 있는 것을 본 뒤 도착한 채 켜짐
        if self.short_cmd_t is not None:
            if not obs.brake_shorted:
                self.brake_low_after_cmd = True
            elif self.brake_low_after_cmd:
                self.brake_rise = True
        elif obs.brake_shorted:
            self.stuck = True                           # 단락 명령 전에 단락 응답
        if self.holding and self.block_first_t is not None:
            self.wait_used += dt                        # 막힘 뒤 버틴 시간(해제 확인·재정지 포함)
        if blocked:
            if self.block_first_t is None:
                self.block_first_t = obs.t
            self.last_block_t = obs.t
        self.first = False


class Fsm:
    def __init__(self, stop_ratio=None) -> None:
        # stop_ratio(q, v): 정지 토크 비율 모델(연결 층). 주면 계획 구간 시간마다 정지 토크 검사를 한다(명세 decision_fsm 24).
        self._stop_ratio = stop_ratio
        self._plan_scale = None
        self._approved = None
        self._approved_snap = None
        self.track = Track()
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
        self._obstacle_stop = False
        self._obstacle_cleared = False
        self._waiting_stop = False
        self._descending_since = None
        self._elapsed = 0.0
        self._stop_late = False
        self._landing_reported = False
        self._stop_checked = False
        # 고장별 해제 의무(상태와 따로 저장): 엔코더 이상은 사람 확인이 있어야 풀린다(명세 decision_fsm 20)
        self._need_confirm = False
        # 정전 하강 중 막힘: 처음 막힌 시각, 마지막으로 막힌 시각, 단락 제동으로 넘어갔는지
        self._braked = False
        # 안착 신호 순서: 도착 전 접촉·단락 보고(고착 의심), 단락 명령을 낸 관측
        # 따라가기(R-25): 켜짐, 끄기 입력이 들어온 관측에서 켜져 있었는지, 자세 변화 대기, 멀어지는 이동, 선 뒤 보정, 기대기 출발
        self._follow = False
        self._follow_was = False
        self._follow_pending = False
        self._follow_away = False
        self._follow_correct = False
        self._follow_from_recline = False
        self._head_warned = False

    def _to(self, state, obs, action="hold", message=None, **kw) -> Command:
        if state in STOP_STATES and self.state != state:
            self.track.request_stop(obs.t, kw.get("stop_by_s") or obs.t + STOP_S)
        if state != "S3":
            self._approved = self._approved_snap = None   # 멈추거나 떠나면 승인을 버린다
        self.state, self._entered = state, obs.t
        return Command(state, action, message, **kw)

    def step(self, obs: Observation) -> Command:
        cmd = self._step(obs)
        if cmd.action != "move":
            self._approved = self._approved_snap = None   # 멈추거나 다른 동작이면 승인을 버린다(다음에는 처음부터 검사)
        return cmd

    def _step(self, obs: Observation) -> Command:
        source = power_source(obs.external_power, obs.reserve_power)
        if self.state == "off":
            return Command("off", "power_off", power="off")
        if source == "none" or self.state == "unpowered":
            return self._to("unpowered", obs, "unpowered", "전원 상실로 낙하 위험", power="none")

        connected = link_alive(obs.last_heartbeat_s, obs.t)
        was_connected, self._connected = self._connected, connected
        pressed = obs.button or not obs.stop_input_ok  # 정지 입력 장치가 죽으면 정지 입력으로 본다(명세 decision_fsm 23)
        was_pressed, self._button_pressed = self._button_pressed, pressed
        if obs.encoder_fault:
            self._need_confirm = True
        was_stopped, self._stopped = self._stopped, obs.stopped
        outage = source == "reserve" or self.state == "outage"
        if outage and self.state != "outage":
            self.track.new_outage()
        self.track.observe(obs, outage, pressed or obs.encoder_fault or obs.gap_violation or obs.collision)
        # 제거 확인과 손바닥이 같은 관측이면 제거 이후의 새 신호를 기다린다.
        obstacle_ready = not self._obstacle_stop or self._obstacle_cleared
        # 정지 입력 해제·제거 확인과 같은 관측의 손바닥은 받지 않는다(R-08·R-12).
        approved = (connected and was_connected and obs.person.palm_new and not pressed
                    and not was_pressed and obstacle_ready)
        if outage or self.state == "S6":
            # 하강 재승인은 정지 확인이나 정지 입력 해제와 다른 관측에서 받는다.
            approved = approved and was_stopped and obs.stopped and not was_pressed
        if pressed:
            self._button_latched = True
        elif approved:
            self._button_latched = False
        # 따라가기는 끄기 입력·정지 입력·연결 끊김·정전에서 꺼지고 새 손바닥으로만 다시 켜진다(R-25).
        self._follow_was = self._follow
        if obs.follow_off or pressed or not connected or outage:
            self._follow_off()
        if obs.gap_violation or obs.collision:
            self._obstacle_stop = True
            self._obstacle_cleared = False
        elif self._obstacle_stop and obs.gap_recovered:
            self._obstacle_cleared = True

        # 정전은 진행 중인 안전모드보다 우선한다. 복전만으로 맞춤을 재개하지 않는다.
        if outage:
            return self._budget(obs, self._emergency(obs, "outage", source, approved), source)
        if self.state == "S0":
            self._resume = "S0"
        if pressed and self.state != "S6":
            if self.state != "S9":
                self._stop_by = obs.t + STOP_S
            late = not obs.stopped and obs.t > self._stop_by
            message = "정지 입력 장치를 확인하세요" if not obs.stop_input_ok else ("정지 기한 초과" if late else None)
            return self._to("S9", obs, message=message, warning_sound=late or not obs.stop_input_ok, stop_by_s=self._stop_by)
        if not connected and self._resume == "S0":
            return self._to("S0", obs, message="PC 연결과 자기 점검을 기다립니다")
        if not connected or self.state == "S6":
            return self._emergency(obs, "S6", source, approved)
        if obs.encoder_fault:
            return self._to("S8", obs, message="관절 위치를 확인하세요")
        if obs.gap_violation or obs.collision:
            return self._to("S7", obs, message="이동 경로를 확인하세요", warning_sound=True)
        if self.state in ("S7", "S8", "S9"):
            # 정지 기한을 넘겼는데 멈추지 않았으면 경고하고 풀지 않는다(hold 요청과 실제 정지를 구별).
            tr = self.track
            late = tr.stop_pending and tr.stop_by is not None and obs.t > tr.stop_by
            if late:
                return Command(self.state, "hold", "정지 기한 초과", True, stop_by_s=tr.stop_by)
            obstacle_ok = self._obstacle_cleared if self._obstacle_stop else True
            confirm_ok = not self._need_confirm or obs.person.confirm
            # 정지 요청 뒤 실제 정지가 확인되고, 그 다음 관측의 새 승인만 받는다(명세 decision_fsm 22)
            stop_ok = tr.stop_done_before(obs.t)
            if obstacle_ok and confirm_ok and stop_ok and not self._button_latched and approved:
                self._obstacle_stop = False
                self._obstacle_cleared = False
                self._need_confirm = False
                return self._to(self._resume, obs)
            return Command(self.state, "hold", "관절 위치를 확인하세요" if self._need_confirm and not confirm_ok else None)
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
            # 대기 예산(막힘 뒤 버틴 시간의 누적)은 매 관측 이력에서 세고 _budget이 모든 분기에서 본다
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
            # 정전 중에는 PC가 꺼져 손바닥을 볼 수 없을 수 있으므로 1 s 비어 있으면 손바닥 없이 이어 내려간다(명세 decision_fsm 21).
            last = self.track.last_block_t
            clear_1s = (outage and not self._button_latched and last is not None
                        and obs.t - last >= RESUME_CLEAR_S - 1e-9)
            if not ((self._obstacle_cleared and approved) or clear_1s) or not obs.stopped:
                return Command(state, "hold", "정지 기한 초과" if first_stop_late else None,
                               first_stop_late, power=source)
            self._obstacle_stop = False
            self._obstacle_cleared = False
        self._waiting_stop = False

        if not outage and self._need_confirm:
            # 관절 위치를 모르면 외장 전원 하강을 하지 않는다. 정전은 전원이 떨어지므로 예외로 내려간다(명세 decision_fsm 20).
            if obs.stopped and approved and obs.person.confirm:
                self._need_confirm = False
                return self._to("S1", obs)
            return Command(state, "hold", "관절 위치를 확인하세요", True, power=source)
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
                tr = self.track
                if tr.stuck:
                    # 정전 첫 관측부터, 도착 전에, 또는 단락 명령 전에 켜진 신호로는 안착을 증명할 수 없다. 차단하지 않는다.
                    return Command(state, "hold", "받침·단락 신호 고착 의심", True, power=source)
                if obs.stopped and tr.contact_rise and obs.rest_supported and tr.short_cmd_t is None:
                    # 꺼져 있던 접촉이 도착한 채 켜졌다 → 단락 명령(명세 decision_fsm 5 (다)).
                    tr.short_cmd_t = obs.t
                    tr.brake_low_after_cmd = not obs.brake_shorted   # 명령 때 꺼져 있어야 이후 상승을 응답으로 본다
                    return Command(state, "short", power=source)
                if obs.stopped and obs.rest_supported and obs.brake_shorted and tr.brake_rise:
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
                       power=source, rest_deg=REST_CMD, remaining_s=remaining)

    def _normal(self, obs):
        # R-23: 용량이 부족하면 모든 이동(맞춤·기대기·후퇴)을 승인·실행 전·진행 중에 멈춘다.
        if not obs.reserve_ok and self.state in ("S3", "S10"):
            return self._low_reserve(obs)
        if obs.events.absent:
            self._follow_off()
            return self._to("S1", obs)
        if obs.follow_off and self._follow_was and self.state in ("S1", "S2", "S3"):
            return self._to("S1", obs, message="따라가기를 껐습니다")
        if obs.events.head_forward:
            # R-06: 눈만 내밀면 화면을 두고 알린다. 이동을 시작하지 않고, 움직이던 중이면 멈춘다.
            self._follow_pending = False
            notify = not self._head_warned
            self._head_warned = True
            self.state = "S1"
            return Command("S1", "hold", "화면은 그대로 둡니다. 고개를 앞으로 내밀고 있어요" if notify else None)
        self._head_warned = False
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
                self._approved = self._approved_snap = None
                return Command("S3", "hold")
            if obs.plan is self._approved and _snapshot(obs.plan) == self._approved_snap:
                # 승인한 그대로의 계획을 실행하는 동안에는 출발 자세 일치를 다시 보지 않는다(움직이면 당연히 어긋난다)
                return Command("S3", "move", speed_scale=self._plan_scale)
            self._approved = self._approved_snap = None   # 값이 바뀐 계획은 처음부터 다시 검사한다
            if obs.plan.result != "ok" or not self._plan_safe(obs.plan, obs.q_now):
                blocked = obs.plan.result == "blocked"
                if blocked and self._follow and self._follow_away and self._follow_from_recline:
                    # 기대기에서 바로 서기로 갈 길이 막히면 후퇴가 대안이다.
                    self._follow_away = self._follow_correct = False
                    return self._to("S10", obs, "retreat", "바로 갈 길이 막혀 화면이 먼저 물러납니다")
                if blocked:  # 막힌 경로는 제거 확인 뒤에만 다시 승인받는다
                    self._obstacle_stop, self._obstacle_cleared = True, False
                return self._to("S7", obs, message="안전한 이동 경로를 확인할 수 없습니다",
                                warning_sound=blocked)
            self._approved, self._approved_snap = obs.plan, _snapshot(obs.plan)
            return Command("S3", "move", speed_scale=self._plan_scale)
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
        return self._to("S3", obs, "plan", target="stored" if away else "measured")

    def _plan_safe(self, plan, q_now=None) -> bool:
        """출발 자세가 있고 현재 엔코더 자세와 맞으며, 목표와 지날 자세가 정상 범위·J3 운전 상한·큰 접힘 연동·여섯 축 형상 규칙을
        지키고, 길 전체도 지키는지(D06-3, D08 H-04, 명세 decision_fsm 9)."""
        try:
            points = (*plan.waypoints, plan.q_goal)
        except TypeError:
            return False
        if not (_finite_pose(plan.q_from) and _finite_pose(q_now) and all(_finite_pose(q) for q in points)):
            return False                                   # 길이 6, 유한값(NaN·무한대 거부)
        if plan.durations_s is not None:
            d = plan.durations_s
            if len(d) != len(points) or not all(isinstance(x, (int, float)) and math.isfinite(x) and x > 0 for x in d):
                return False                               # 구간 시간은 구간 수만큼, 유한한 양수
        if max(abs(a - b) for a, b in zip(plan.q_from, q_now)) > START_MATCH_RAD:
            return False
        if not all(normal_goal(q) and six_axis_ok(q) for q in points):
            return False
        start, rest, self._plan_scale = plan.q_from, points, None
        if not normal_goal(plan.q_from):
            # 운전 범위 밖(J3 < −85°)에서 켜졌으면 J3만 안쪽으로 천천히 되돌리는 첫 구간만 받는다(명세 decision_fsm 25).
            if not recovery_segment_ok(plan.q_from, points[0]):
                return False
            # 되돌림 구간의 계획 시간이 속도 비율 0.10의 사다리꼴보다 짧으면 실행 속도가 비율을 넘는다
            if plan.durations_s is None or plan.durations_s[0] < trapezoid_duration(plan.q_from, points[0], RECOVERY_SCALE) - 1e-6:
                return False
            start, rest, self._plan_scale = points[0], points[1:], RECOVERY_SCALE
        if rest and not normal_route(start, rest):
            return False
        seq = (plan.q_from, *points)
        if not all(six_axis_segment_ok(a, b) for a, b in zip(seq, seq[1:])):
            return False
        return self._stop_check(plan, seq)

    def _stop_check(self, plan, seq) -> bool:
        """구간마다 계획 시간이 정지 토크 검사(150 ms 정지, × 1.35, 전류 한도 95 %)를 통과하는 시간 이상인지(D06-4)."""
        if self._stop_ratio is None:
            return True
        if plan.durations_s is None or len(plan.durations_s) != len(seq) - 1:
            return False
        for (a, b), given in zip(zip(seq, seq[1:]), plan.durations_s):
            need = stop_checked_duration(a, b, self._stop_ratio)
            if need is None or given < need[0] - 1e-6:
                return False
        return True

    def _budget(self, obs, cmd, source) -> Command:
        """정전 중 버티는 모든 분기에서 남은 대기 예산을 본다(명세 decision_fsm 21). 막힘 뒤 버틴 시간이 한도에 닿거나
        보조전원 감시가 남은 대기를 0으로 알리면 세 관절 단락 제동으로 넘어가고 되돌리지 않는다."""
        tr = self.track
        if cmd.action in ("power_off", "unpowered"):
            return cmd
        if self._braked:
            return Command("outage", "short_brake", "보조전원 한도: 단락 제동으로 천천히 내려앉습니다", True, power=source)
        holding = cmd.action != "descend"
        over = tr.block_first_t is not None and tr.wait_used >= BLOCK_WAIT_S - 1e-9
        empty = obs.reserve_wait_s is not None and obs.reserve_wait_s <= 0
        if holding and (over or empty) and cmd.action != "short":
            self._braked = True
            tr.holding = False
            return Command("outage", "short_brake", "보조전원 한도: 단락 제동으로 천천히 내려앉습니다", True, power=source)
        tr.holding = holding
        return cmd

    def _low_reserve(self, obs) -> Command:
        return self._to("S1", obs, message="예비 전원 용량을 확인하세요", warning_sound=True)
