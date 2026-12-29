"""D06-5. 보드의 정지·하강 판단이 PC의 맞춤 승인보다 우선한다.

한 관측의 판단 순서(명세 decision_fsm 26): 입력 유효성 검사 → 관측 이력 갱신 → 상태 판단(후보 명령) → 정전 대기 예산
→ 최종 출력 확정 → 확정된 출력만 이력에 기록. 후보 명령은 이력을 바꾸지 못한다.
"""
from __future__ import annotations

import math

from eye_level_arm.config import load_config
from eye_level_arm.control.install import ready
from eye_level_arm.control.motion import plan_descent, stop_checked_duration, trapezoid_duration
from eye_level_arm.interfaces import Command, Observation, PersonState, PostureEvents, SelfCheck
from eye_level_arm.io.sim import StopTorqueModel, static_ok
from eye_level_arm.safety.safety import (interlock_segment_ok, link_alive, normal_goal, normal_route, power_source, recovery_segment_ok,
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
PREDICT_MAX_S = CONFIG["power"]["budget_predict_max_s"]
START_MATCH_RAD = math.radians(MOTION["start_match_deg"])
RECOVERY_SCALE = CONFIG["joint"]["recovery_speed_scale"]
STOP_STATES = ("S6", "S7", "S8", "S9", "outage")
EPS = 1e-9
BRAKE_MSG = "보조전원 한도: 단락 제동 요청 · 안착 미확인 · 화면을 지지하세요"


def _finite_pose(q) -> bool:
    try:
        return q is not None and len(q) == 6 and all(math.isfinite(float(v)) for v in q)
    except (TypeError, ValueError):
        return False


def _snapshot(plan):
    """계획 내용의 불변 사본. 형식이 틀리면 None(명세 decision_fsm 9)."""
    def tup(v):
        return None if v is None else tuple(tuple(map(float, x)) if isinstance(x, (tuple, list)) else float(x) for x in v)
    try:
        return (str(plan.result), tup(plan.q_goal), tup(plan.q_from), tuple(tup(w) for w in plan.waypoints),
                tup(plan.durations_s))
    except Exception:  # noqa: BLE001 — 어떤 형식 오류도 "알 수 없는 계획"으로 본다
        return None


def _flag(v, default: bool) -> bool:
    """참·거짓 입력. 형식이 틀리면(None 등) 안전 쪽 기본값."""
    if isinstance(v, bool):
        return v
    if isinstance(v, int) and v in (0, 1):
        return bool(v)
    if getattr(getattr(v, "dtype", None), "kind", None) == "b":
        return bool(v)
    return default


def _num(v, default=None):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


# 형식이 틀린 참·거짓 입력의 안전 쪽 기본값: 정지 원인은 켜진 것으로, 확인 신호는 꺼진 것으로 본다.
_FLAG_DEFAULTS = dict(button=True, encoder_fault=True, gap_violation=True, gap_recovered=False, aligned=False,
                      at_recline=False, to_recline=False, registered=False, external_power=False, reserve_power=False,
                      reserve_ok=False, collision=True, stopped=False, at_rest=False, rest_supported=False,
                      brake_shorted=False, follow_off=False, posture_moving=False, person_closing=False,
                      stop_input_ok=False, same_standing_target=False)


def _clean(obs) -> Observation | None:
    """입력 유효성 검사(판단 순서 ①). 시각이 유한하지 않으면 None, 나머지 형식 오류는 안전 쪽 기본값으로 바꾼다."""
    t = _num(getattr(obs, "t", None))
    if t is None:
        return None
    p = getattr(obs, "person", None)
    person = PersonState(_flag(getattr(p, "face_visible", False), False), _num(getattr(p, "last_seen_s", None), t),
                         getattr(p, "eye", None), getattr(p, "gaze", None), getattr(p, "shoulder_l", None),
                         getattr(p, "shoulder_r", None), _flag(getattr(p, "palm_new", False), False),
                         _flag(getattr(p, "confirm", False), False), _flag(getattr(p, "item_removed", False), False),
                         fist_new=_flag(getattr(p, "fist_new", False), False))
    e = getattr(obs, "events", None)
    events = PostureEvents(*(_flag(getattr(e, k, False), False)
                             for k in ("posture_changed", "head_forward", "absent", "shoulder_forward")))
    flags = {k: _flag(getattr(obs, k, d), d) for k, d in _FLAG_DEFAULTS.items()}
    q = getattr(obs, "q_now", None)
    checks = getattr(obs, "checks", None)
    toward = getattr(obs, "move_toward_person", None)
    wait = getattr(obs, "reserve_wait_s", None)
    return Observation(
        t=t, person=person, events=events, last_heartbeat_s=_num(getattr(obs, "last_heartbeat_s", None)),
        plan=getattr(obs, "plan", None), checks=checks if isinstance(checks, SelfCheck) else None,
        q_now=tuple(float(v) for v in q) if _finite_pose(q) else None,
        posture_held_s=max(0.0, _num(getattr(obs, "posture_held_s", 0.0), 0.0)),
        move_toward_person=toward if isinstance(toward, bool) else None,
        reserve_wait_s=None if wait is None else _num(wait, 0.0),   # 읽을 수 없는 추정은 0(남은 대기 없음)으로 본다
        **flags)


class Track:
    """관측 이력(명세 decision_fsm 26). observe는 판단 전에, commit은 최종 출력이 정해진 뒤에만 부른다.

    - 정지: 정지 요청이 남았는지, 기한, 지금까지 이어진 정지가 시작된 시각.
    - 막힘: 정전 한 번 동안 마지막으로 막힌 시각.
    - 안착 순서(stage): 0 없음 → 2 도착·정지인 채 접촉이 켜짐(직전 관측에서 접촉·응답이 꺼져 있었음. 직전부터 도착·정지 필요)
      → 3 단락 명령을 실제로 냄 → 4 그 뒤 관측에서 응답 켜짐. 도착·정지·접촉·응답 가운데 하나라도 꺼지거나 응답이 명령보다
      먼저 켜지면 0으로 돌아가고, 접촉이 다시 꺼졌다 켜져야 한다.
    - 정전 한 번: 정전 첫 관측부터 버틴 시간 합.
    """

    def __init__(self):
        self.t_prev = None
        self.dt = 0.0
        self.last_state = None
        self.last_action = None
        self.stop_pending = False
        self.stop_by = None
        self.stop_since = None
        self.moved = False            # 이동 명령을 낸 뒤 아직 정지를 보지 못함(새 실행은 정지를 본 뒤에만)
        self.last_block_t = None
        self.stage = 0
        self.short_cmd_t = None
        self.suspect = False
        self.new_outage()

    def new_outage(self, latched=False):
        self.first = True
        self.requires_palm = latched          # 정전 전 걸린 정지는 새 승인으로만 해제
        self.wait_used = 0.0
        self.last_block_t = None      # 정전 전 막힘은 1 s 비움으로 풀지 않는다(새 승인 필요, R-08). 예산은 위에서 센다

    def stop_ok(self, t) -> bool:
        """정지 요청이 남지 않았고, 이번 관측보다 앞선 관측부터 지금까지 정지가 이어졌는지."""
        return not self.stop_pending and self.stop_since is not None and self.stop_since < t

    def observe(self, obs, outage, blocked):
        dt = 0.0 if self.t_prev is None else max(0.0, obs.t - self.t_prev)
        self.dt, self.t_prev = dt, obs.t
        if outage and not self.first and self.last_state == "outage" and self.last_action == "hold":
            self.wait_used += dt                    # 직전 최종 출력이 버팀이었던 시간
        # 정지: 멈춰 있어야 할 때 다시 움직이면 확인을 무효로 하고 새 기한으로 다시 요구한다
        if obs.stopped:
            if self.stop_since is None:
                self.stop_since = obs.t
            self.stop_pending = False
            self.moved = False
        else:
            if (self.stop_since is not None and not self.stop_pending and self.last_state in STOP_STATES
                    and self.last_action == "hold"):
                self.stop_pending, self.stop_by = True, obs.t + STOP_S
            self.stop_since = None
        if blocked:
            self.last_block_t = obs.t
        # 안착 순서
        contact, response = obs.rest_supported, obs.brake_shorted
        if not (obs.at_rest and obs.stopped):
            self.stage = 0
        elif self.stage in (0, 1):
            self.stage = 2 if (contact and not response and self.stage == 1) else (1 if not (contact or response) else 0)
        elif self.stage == 2:
            self.stage = 0 if (response or not contact) else 2
        elif self.stage == 3:
            self.stage = 0 if not contact else (4 if response else 3)
        elif self.stage == 4:
            self.stage = 4 if (contact and response) else 0
        if self.stage < 3:
            self.short_cmd_t = None
        self.suspect = (contact or response) and self.stage in (0, 1)
        if outage:
            self.first = False

    def commit(self, cmd, obs):
        """확정된 출력만 이력에 남긴다."""
        if cmd.state in STOP_STATES and cmd.state != self.last_state and not self.stop_pending:
            self.stop_pending, self.stop_by = True, cmd.stop_by_s or obs.t + STOP_S
        if cmd.state in STOP_STATES and cmd.state != self.last_state:
            self.stop_since = None              # 요청 뒤의 정지 확인만 센다
        if cmd.action == "move":
            self.moved = True
        if cmd.action == "short" and self.stage == 2:
            self.stage, self.short_cmd_t = 3, obs.t
        self.last_state, self.last_action = cmd.state, cmd.action


class Fsm:
    def __init__(self, stop_ratio=None, return_check=None, *, descent_refusal=None) -> None:
        # stop_ratio(q, v): 정지 토크 비율 모델(연결 층). 주면 계획 구간 시간마다 정지 토크 검사를 한다(명세 decision_fsm 24).
        self._stop_ratio = stop_ratio
        # return_check(q_goal): 목표 자세에서 사람 세 자세 모두에 대해 정전 복귀 순서가 있는지(명세 decision_fsm 28).
        # 주지 않으면 검사하지 않는다(판정 자료는 미리 계산한 표로 채울 남은 일).
        self._return_check = return_check
        self._descent_refusal = descent_refusal  # 실행기가 하강을 시작할 수 없으면 사유를 반환
        self._descent_reason = None
        self._descent_ratio = stop_ratio
        self._plan_scale = None
        self._approved = None
        self._approved_snap = None
        self.track = Track()
        self.guard_trips = 0          # 내부 판단 오류 보호가 쓰인 횟수(불변 조건 시험에서 0이어야 한다)
        self.state = "S0"
        self._entered = 0.0
        self._lean_warned = False
        self._stop_by = None
        self._fist_stop = False
        self._manual_hold = False
        self._button_latched = False
        self._button_pressed = False
        self._stopped = False
        self._connected = False
        self._resume = "S0"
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
        if state != "S3":
            self._approved = self._approved_snap = None   # 멈추거나 떠나면 승인을 버린다
        if state != "S9":
            self._fist_stop = self._manual_hold = False
        self.state, self._entered = state, obs.t
        return Command(state, action, message, **kw)

    def step(self, obs: Observation) -> Command:
        if self.state == "off":
            return Command("off", "power_off", power="off")
        clean = _clean(obs)                                            # ① 입력 유효성 검사
        if clean is None or (self.track.t_prev is not None and clean.t < self.track.t_prev):
            # 시각을 믿을 수 없으면 이력을 바꾸지 않고 그 자리에서 버틴다(정전 중이면 예산은 다음 유효 관측에서 센다)
            return Command(self.state, "hold", "입력 시각 오류", True)
        try:
            cmd = self._step(clean)                                    # ② 이력 갱신 → ③ 판단 → ④ 예산
        except Exception:  # noqa: BLE001 — 마지막 보호. 불변 조건 시험에서는 한 번도 쓰이지 않아야 한다
            self.guard_trips += 1
            cmd = Command(self.state, "hold", "내부 판단 오류", True)
        self.track.commit(cmd, clean)                                  # ⑤·⑥ 확정된 출력만 기록
        if cmd.action != "move":
            self._approved = self._approved_snap = None   # 멈추거나 다른 동작이면 승인을 버린다(다음에는 처음부터 검사)
        return cmd

    def _step(self, obs: Observation) -> Command:
        source = power_source(obs.external_power, obs.reserve_power)
        if source == "none" or self.state == "unpowered":
            self.track.observe(obs, False, True)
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
            self.track.new_outage(self._button_latched or self._obstacle_stop)
        self.track.observe(obs, outage, pressed or obs.encoder_fault or obs.gap_violation or obs.collision)
        # 제거 확인과 손바닥이 같은 관측이면 제거 이후의 새 신호를 기다린다.
        obstacle_ready = not self._obstacle_stop or self._obstacle_cleared
        # 정지 입력 해제·제거 확인과 같은 관측의 손바닥은 받지 않는다(R-08·R-12).
        approved = (connected and was_connected and obs.person.palm_new and not obs.person.fist_new and not pressed
                    and not was_pressed and obstacle_ready)
        if outage or self.state == "S6":
            # 하강 재승인은 정지 확인이나 정지 입력 해제와 다른 관측에서 받는다.
            approved = approved and was_stopped and self.track.stop_ok(obs.t) and not was_pressed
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

        overloaded = obs.q_now is not None and not obs.encoder_fault and not static_ok(obs.q_now)
        if overloaded and (outage or not pressed or self.state == "S6"):
            self._follow_off()
            message = "정지 토크 여유 부족" if static_ok(obs.q_now, 1.) else "정지 토크 한도 초과"
            if outage:
                if self.state != "outage":
                    self._emergency(obs, "outage", source, approved)
                elif not self._waiting_stop:
                    self._waiting_stop = True
                    self._stop_by = obs.t + STOP_S
                if not obs.stopped and obs.t >= self._stop_by:
                    self._stop_late = True
                    message += " · 정지 기한 초과"
            cmd = self._to("outage" if outage else "S8", obs, message=message + " · 화면을 지지하세요",
                           warning_sound=True, power=source, stop_by_s=self._stop_by if outage else None)
            return self._budget(obs, cmd, source) if outage else cmd

        # 정전은 진행 중인 안전모드보다 우선한다. 복전만으로 맞춤을 재개하지 않는다.
        if outage:
            return self._budget(obs, self._emergency(obs, "outage", source, approved), source)   # ④ 예산
        if pressed and self.state != "S6":
            self._fist_stop = self._manual_hold = False
            if self.state != "S9":
                self._stop_by = obs.t + STOP_S
            late = not obs.stopped and obs.t > self._stop_by
            message = "정지 입력 장치를 확인하세요" if not obs.stop_input_ok else ("정지 기한 초과" if late else None)
            if overloaded:
                message = (message or "정지 입력") + " · 정지 토크 부족 · 화면을 지지하세요"
            return self._to("S9", obs, message=message, warning_sound=late or not obs.stop_input_ok or overloaded,
                            stop_by_s=self._stop_by)
        if not connected and self._resume == "S0":
            return self._to("S0", obs, message="PC 연결과 자기 점검을 기다립니다")
        if not connected or self.state == "S6":
            return self._emergency(obs, "S6", source, approved)
        if obs.encoder_fault:
            return self._to("S8", obs, message="관절 위치를 확인하세요")
        if obs.gap_violation or obs.collision:
            return self._to("S7", obs, message="이동 경로를 확인하세요", warning_sound=True)
        if self.state in ("S7", "S8", "S9"):
            if obs.events.absent:
                self._manual_hold = False
            # 정지 기한을 넘겼는데 멈추지 않았으면 경고하고 풀지 않는다(hold 요청과 실제 정지를 구별).
            tr = self.track
            late = tr.stop_pending and tr.stop_by is not None and obs.t > tr.stop_by
            if late:
                return Command(self.state, "hold", "정지 기한 초과", True, stop_by_s=tr.stop_by)
            obstacle_ok = self._obstacle_cleared if self._obstacle_stop else True
            confirm_ok = not self._need_confirm or obs.person.confirm
            # 정지 요청 뒤 실제 정지가 확인되어 지금까지 이어지고, 그 다음 관측의 새 승인만 받는다(명세 decision_fsm 22)
            stop_ok = tr.stop_ok(obs.t)
            if self._fist_stop and stop_ok:
                if not self._manual_hold:
                    return self._to("S1", obs)
                if (approved and not obs.events.head_forward and not obs.events.shoulder_forward
                        and not obs.follow_off):
                    if not obs.reserve_ok:
                        return Command("S9", "hold", "예비 전원 용량을 확인하세요", warning_sound=True)
                    self._follow = True
                    return self._to("S3", obs, "plan", target="measured")
                return Command("S9", "hold")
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
            self._landing_reported = outage and (obs.rest_supported or obs.brake_shorted) and self.track.stage < 2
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
            # 대기 예산(정전 첫 관측부터 버틴 시간의 누적)은 매 관측 이력에서 세고 _budget이 모든 분기에서 본다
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
            clear_1s = (outage and not self.track.requires_palm and not self._button_latched and last is not None
                        and obs.t - last >= RESUME_CLEAR_S - 1e-9)
            if not ((self._obstacle_cleared and approved) or clear_1s) or not obs.stopped:
                return Command(state, "hold", "정지 기한 초과" if first_stop_late else None,
                               first_stop_late, power=source)
            self.track.requires_palm = False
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
                if tr.stage == 4:
                    # 도착·정지 → 접촉 상승 → 실제로 낸 단락 명령 → 응답 상승이 끊기지 않고 이어졌다(명세 decision_fsm 5 (다)).
                    late = elapsed > DESCENT_S or self._stop_late
                    return self._to("off", obs, "power_off", "복귀 확인 지연" if late else None,
                                    warning_sound=late, power="off")
                if tr.stage == 2:
                    # 도착·정지 뒤 꺼져 있던 접촉이 켜졌다 → 단락 명령. 최종 출력이 short일 때만 이력에 남는다.
                    return Command(state, "short", power=source)
                if remaining == 0:
                    missing = [name for ok, name in ((obs.stopped, "정지"), (obs.rest_supported, "받침 지지"),
                                                     (obs.brake_shorted, "단락 전환")) if not ok]
                    if missing:
                        return Command(state, "hold", "확인 대기: " + "·".join(missing), True, power=source)
                if tr.suspect or remaining == 0:
                    # 순서 없이 켜진 접촉·응답으로는 안착을 증명할 수 없다. 차단하지 않는다.
                    return Command(state, "hold", "받침·단락 신호 고착 의심", True, power=source)
                return Command(state, "hold", "정지 기한 초과" if first_stop_late else None,
                               first_stop_late, power=source)
            if obs.stopped and approved:
                return self._to("S1", obs)
            return Command(state, "hold", power=source)
        if outage and remaining == 0:
            self._descending_since = obs.t  # 기한이 지난 뒤에도 지연 시간을 센다
            return Command(state, "hold", "휴식 자세 도착 미확인", True, power=source)
        if outage and self._braked:
            return Command(state, "short_brake", BRAKE_MSG, True, power=source)
        if self._descent_refusal is not None:
            try:
                reason = self._descent_refusal(obs.t)
            except Exception:
                self.guard_trips += 1
                reason = "계획 검사 오류"
            if reason is not None:
                # 같은 관측에서 hold를 확정해야 첫 대기 구간부터 정전 예산에 포함된다.
                return Command(state, "hold", f"하강 거부 · {reason} · 화면을 지지하세요", True, power=source)
        self._descending_since = obs.t
        return Command(state, "descend", "정지 기한 초과" if first_stop_late else None, first_stop_late,
                       power=source, rest_deg=REST_CMD, remaining_s=remaining)

    def _normal(self, obs):
        # R-23: 용량이 부족하면 모든 이동(맞춤·기대기·후퇴)을 승인·실행 전·진행 중에 멈춘다.
        low = not obs.reserve_ok and self.state in ("S3", "S10")
        if obs.person.fist_new and self._registered:
            # 이동 중 관절 위치를 잃은 경우에는 사람 확인 의무가 먼저다.
            self._follow_off()
            if self.state == "S3" and self._approved_snap is not None and obs.q_now is None:
                self._need_confirm = True
                return self._to("S8", obs, message="관절 위치를 확인하세요")
            self._fist_stop = self._manual_hold = True
            self._stop_by = obs.t + STOP_S
            message = "화면을 이 자리에 고정합니다"
            if not obs.reserve_ok:
                message += " · 예비 전원 용량을 확인하세요"
            return self._to("S9", obs, message=message, warning_sound=not obs.reserve_ok, stop_by_s=self._stop_by)
        if obs.events.absent:
            self._follow_off()
            return self._low_reserve(obs) if low else self._to("S1", obs)
        if low:
            return self._low_reserve(obs)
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
                return self._to("S1", obs, finish_move=True)
            if self._follow_correct and obs.posture_held_s >= FOLLOW_HOLD_S and not obs.posture_moving:
                self._follow_correct = False
                if not obs.same_standing_target:
                    return Command("S3", "plan", target="measured")
            if obs.plan is None:
                self._approved = self._approved_snap = None
                return Command("S3", "hold")
            snap = _snapshot(obs.plan)
            if self._approved_snap is not None and snap == self._approved_snap:
                # 승인한 내용 그대로의 실행: 출발각 일치는 다시 보지 않지만(움직이면 어긋난다) 현재각은 매 관측 본다
                if obs.q_now is None:
                    self._need_confirm = True
                    return self._to("S8", obs, message="관절 위치를 확인하세요")
                return Command("S3", "move", speed_scale=self._plan_scale)
            self._approved = self._approved_snap = None   # 내용이 바뀐 계획은 새 실행으로 처음부터 다시 검사한다
            result = snap[0] if snap is not None else None
            self._descent_reason = None
            if result != "ok" or not self._plan_safe(obs.plan, obs.q_now):
                blocked = result == "blocked"
                if blocked and self._follow and self._follow_away and self._follow_from_recline:
                    # 기대기에서 바로 서기로 갈 길이 막히면 후퇴가 대안이다.
                    self._follow_away = self._follow_correct = False
                    return self._to("S10", obs, "retreat", "바로 갈 길이 막혀 화면이 먼저 물러납니다")
                if blocked:  # 막힌 경로는 제거 확인 뒤에만 다시 승인받는다
                    self._obstacle_stop, self._obstacle_cleared = True, False
                return self._to("S7", obs, message=self._descent_reason or "안전한 이동 경로를 확인할 수 없습니다",
                                warning_sound=blocked)
            if self.track.moved:
                # 이동 명령 뒤 아직 정지를 보지 못했다: 멈춘 것을 본 뒤에만 새 실행을 시작한다(명세 decision_fsm 9)
                return Command("S3", "hold", "정지 확인 뒤 새 계획을 실행합니다")
            self._approved, self._approved_snap = obs.plan, snap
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
        except Exception:  # noqa: BLE001 — 형식 오류는 거부
            return False
        if not (_finite_pose(plan.q_from) and _finite_pose(q_now) and all(_finite_pose(q) for q in points)):
            return False                                   # 길이 6, 유한값(NaN·무한대 거부)
        if plan.durations_s is not None:
            d = plan.durations_s
            try:
                if len(d) != len(points) or not all(isinstance(x, (int, float)) and math.isfinite(x) and x > 0 for x in d):
                    return False                           # 구간 시간은 구간 수만큼, 유한한 양수
            except TypeError:
                return False
        if max(abs(a - b) for a, b in zip(plan.q_from, q_now)) > START_MATCH_RAD:
            return False
        if not all(normal_goal(q) and six_axis_ok(q) for q in points):
            return False
        start, rest, self._plan_scale = plan.q_from, points, None
        if not normal_goal(plan.q_from):
            # 운전 범위 밖(J3 < −85°)에서 켜졌으면 J3만 안쪽으로 천천히 되돌리는 첫 구간만 받는다(명세 decision_fsm 25).
            if not recovery_segment_ok(plan.q_from, points[0]):
                self._descent_reason = "복구 거부 · 화면을 손으로 지지하세요"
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
        return self._stop_check(plan, seq) and self._return_ok(plan.q_goal)

    def _return_ok(self, q_goal) -> bool:
        """목표 자세에서 정전 복귀 경로가 사람 세 자세 모두에 대해 있는지. 판정이 거짓이거나 실패하면 가지 않는다(명세 decision_fsm 28)."""
        try:
            if self._descent_ratio is None:
                self._descent_ratio = StopTorqueModel().ratio
            plan = plan_descent(q_goal, tuple(map(math.radians, REST)),
                                lambda a, b: interlock_segment_ok(a, b, returning=True) and six_axis_segment_ok(a, b),
                                self._descent_ratio)
            if plan.result != "ok":
                self._descent_reason = plan.reason
                return False
            if self._return_check is None:
                return True
            return self._return_check(tuple(q_goal)) is True
        except Exception:  # noqa: BLE001 — 판정하지 못한 목표는 승인하지 않는다
            return False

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
        """정전 대기 예산(명세 decision_fsm 21, 판단 순서 ④). 정전 첫 관측부터 버틴 시간 합이 한도에 닿으면(하강 후보보다 먼저),
        지금 버티면 다음 관측까지 한도를 넘게 되면, 보조전원 감시가 남은 대기를 0으로 알리면 세 관절 단락 제동으로 넘어가고
        되돌리지 않는다. 단락 명령·차단은 그대로 둔다."""
        tr = self.track
        if cmd.state not in ("outage", "off"):
            return cmd                                  # 정전에서 벗어나는 승인(쉬는 자세에서 손바닥)
        if self._braked:
            return Command("outage", "short_brake", BRAKE_MSG, True, power=source)
        if cmd.action in ("short", "power_off"):
            return cmd
        holding = cmd.action == "hold"
        reached = tr.wait_used >= BLOCK_WAIT_S - EPS
        # 관측 간격이 판단 주기(2 ms~100 ms) 안이면 다음 관측까지 버틴 시간을 미리 본다
        ahead = holding and tr.dt <= PREDICT_MAX_S + EPS and tr.wait_used + tr.dt > BLOCK_WAIT_S + EPS
        empty = holding and obs.reserve_wait_s is not None and obs.reserve_wait_s <= 0
        if reached or ahead or empty:
            self._braked = True
            return Command("outage", "short_brake", BRAKE_MSG, True, power=source)
        return cmd

    def _low_reserve(self, obs) -> Command:
        self._follow_off()
        return self._to("S1", obs, message="예비 전원 용량을 확인하세요", warning_sound=True)
