"""통합 실행(최소 장면 하나): python -m eye_level_arm.run [--out results/run]

**대본으로 돌려 보는 실행이다.** 사람의 눈 위치·어깨·손바닥·정지 입력·생존 신호는 시험 대본이 주는 시뮬레이션 값이고
카메라 인식은 없다. 간격 위반·엔코더 고장·자기 점검은 이 대본에서 쓰지 않으며(거짓·정상으로 고정) 별도 함수 시험에서 본다.

한 걸음(2 ms)마다: 생존 신호·정지 입력 → 관측(엔코더 각·정지 여부·정렬) → 상태 기계 → 사다리꼴 명령 → mj_step.
사람 상태(눈·자세 변화)는 10 Hz로 갱신한다(D06-6). 이동·되돌림은 plan_route로, 하강은 plan_descent로
경로 검사·정지 토크 검사·구간 시간을 붙이고, 실행기는 그 시간 그대로 같은 사다리꼴 함수로 명령한다. 계획 요청이 오면
명령을 150 ms로 감속하고 모의 관절이 실제로 멈춘 것을 본 뒤에 새 계획으로 출발한다. 끝난 경로는 바로 비워,
맞춤을 마친 뒤 연결이 끊겨도 하강 계획을 세운다.

기본 대본: 쉬는 자세 → 등록 → 손바닥 → 앉기 → 기대기(따라가기) → 일어서기(따라가기, 선 뒤 보정) → 다시 앉기(따라가기)
→ 이동 중 PC 정지 입력 → 해제·정지 확인 뒤 손바닥 → 기대기(따라가기 꺼짐이라 제안 → 손바닥) → 이동 중 PC 연결 끊김 → 정지
→ 외장 전원으로 쉬는 자세. 끝나면 같은 기록에서 요구별로 채점하고, 이 대본이 다루지 않은 요구는 "미판정"으로 남긴다.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

from eye_level_arm.config import load_config
from eye_level_arm.control.ik import PANEL, PIVOTS, panel
from eye_level_arm.control.motion import (alignment_error, plan_move, plan_descent, route_command,
                                          stop_velocity, standing_drop, can_keep_standing)
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import Observation, SelfCheck
from eye_level_arm.io.notify import heartbeat, show_popup
from eye_level_arm.io.sim import ArmSim, StopTorqueModel
from eye_level_arm.logging.judge import LIMIT, alignment_checks, first_stable_entry, within_deadline
from eye_level_arm.logging.logger import log_event, write_result
from eye_level_arm.perception.posture import PostureMonitor, center
from eye_level_arm.perception.perception import read_person
from eye_level_arm.safety.safety import interlock_segment_ok, six_axis_segment_ok

CFG = load_config()
ROOT = Path(__file__).resolve().parents[2]
DT = CFG["cycle"]["step_ms"] / 1000
EVERY = CFG["cycle"]["perception_every_steps"]
DECEL = CFG["safety"]["stop_decel_s"]
REST = np.radians([CFG["rest"][f"j{k}_deg"] for k in range(1, 7)])
FLOOR_Z = -0.7145
G32 = math.radians(32)
# 시뮬레이션 사람(사용자 영상 눈 위치, 모델 좌표 m)
EYES = {
    "sit": ((0.0, -0.76092, 1.19865 + FLOOR_Z), (0.0, 1.0, 0.0)),
    "recline": ((0.0, -1.04641, 0.90211 + FLOOR_Z), (0.0, math.cos(G32), math.sin(G32))),
    "stand": ((0.0, -0.80789, 1.56003 + FLOOR_Z), (0.0, 1.0, 0.0)),
}
# 대본: (시각 s, 사건)
SCRIPT = [(0.5, "register"), (1.0, "palm"), (12.0, "to_recline"), (25.0, "to_stand"), (38.0, "to_sit"),
          (42.0, "button_on"), (42.5, "button_off"), (43.5, "palm"), (46.0, "to_recline"), (51.0, "palm"),
          (53.0, "link_loss"), (120.0, "end")]
SIT_STAND = SCRIPT[:2] + [(12., "to_stand"), (25., "end")]
TRANSIT_S = 1.5    # 자세를 바꾸는 데 걸리는 시간(시뮬레이션 값)
# D07 desk_final 키프레임의 좌우 어깨 중점 (받침 기준 y,z)
SHOULDERS = {"sit": (-.81092, .28415), "stand": (-.85789, .64553),
             "recline": (-.973533, .000531)}
# R-25 사전 등록 예시. 대본의 실제 목적지와 별개인 사용자 프로필.
STORED = ((0., -.80789, .84553), (0., 1., 0.))


def segment_ok(a, b):
    return interlock_segment_ok(a, b) and six_axis_segment_ok(a, b)


def descent_segment_ok(a, b):
    return interlock_segment_ok(a, b, returning=True) and six_axis_segment_ok(a, b)


class Scenario:
    """시각 → 사람 입력(눈·시선·어깨·손바닥·정지 입력)과 생존 신호."""

    def __init__(self, script=None, seed=0, height_cm=None):
        script = SCRIPT if script is None else script
        self.rng = np.random.default_rng(seed)
        self.offset = {name: self.rng.uniform(-.02, .02, 2) if seed else np.zeros(2)
                       for name in EYES}
        self.scale = 1.
        self.stored = STORED
        if height_cm is not None:
            h = height_cm*.01*CFG["standing"]["eye_ratio"]
            self.scale = h / 1.56003
            self.offset = {name: np.zeros(2) for name in EYES}
            self.offset["stand"][1] = h - 1.56003
            self.offset["recline"][1] = (1-self.scale)*(1.19865-.90211)
            self.stored = ((0., STORED[0][1], h+FLOOR_Z), STORED[1])
        self.duration = TRANSIT_S
        self.end_t = script[-1][0]
        self.posture, self.prev, self.change_t = "sit", "sit", -10.0
        self.palm_ts = [w for w, e in script if e == "palm"]
        self.palm_t = self.palm_ts[0] if self.palm_ts else None
        self.register_t = next((w for w, e in script if e == "register"), math.inf)
        self.buttons = [(w, e == "button_on") for w, e in sorted(script, key=lambda item: item[0])
                        if e in ("button_on", "button_off")]
        self.button_on_t = next((w for w, on in self.buttons if on), None)
        self.button_off_t = next((w for w, on in self.buttons if not on), None)
        self.loss_t = next((w for w, e in script if e == "link_loss"), None)
        self.changes = [(round(w + self.rng.uniform(-.3, .3), 1) if seed else w, e[3:])
                        for w, e in script if e.startswith("to_")]
        self.durations = {w: round(self.rng.uniform(1.2, 1.8), 1) if seed else TRANSIT_S
                          for w, _ in self.changes}

    def update(self, t):
        for when, posture in self.changes:
            if abs(t - when) < DT / 2:
                self.duration = self.durations[when]
                self.prev, self.posture, self.change_t = self.posture, posture, t

    def fraction(self, t):
        return min(1., max(0., (t - self.change_t) / self.duration))

    def eye(self, t):
        e0, g0 = EYES[self.prev]
        e1, g1 = EYES[self.posture]
        u = self.fraction(t)
        e = np.add(np.multiply(e0, 1 - u), np.multiply(e1, u))
        g = np.add(np.multiply(g0, 1 - u), np.multiply(g1, u))
        e[1:] += (1-u)*self.offset[self.prev] + u*self.offset[self.posture]
        return e, g / np.linalg.norm(g)

    def shoulder(self, t):
        u = self.fraction(t)
        def shoulders(name):
            e = np.array(EYES[name][0][1:])
            return self.offset[name] + e + self.scale*(SHOULDERS[name]-e)
        return (1-u)*shoulders(self.prev) + u*shoulders(self.posture)

    def sample(self, t, sim):
        yz = self.shoulder(t)
        eye, gaze = self.eye(t)
        bound = CFG["standing"]["observation_noise_m"]
        noise = self.rng.uniform(-bound, bound, 4)
        eye[1:] += noise[:2]
        return read_person(sim.model, sim.data, dict(t=t, eye=eye, gaze=gaze, shoulder=yz+noise[2:]))

    def palm(self, t):
        return any(0 <= t - p < DT / 2 for p in self.palm_ts)

    def button(self, t):
        return next((on for when, on in reversed(self.buttons) if when <= t), False)

    def heartbeat_ok(self, t):
        return self.loss_t is None or t < self.loss_t


def toward(q_now, q_goal, eye):
    """계획 끝점에서 관측한 눈 또는 어깨와 화면 사이 거리가 줄어드는지(따라가기 방향 판정)."""
    y0, z0, _ = panel(q_now)
    y1, z1, _ = panel(q_goal)
    return math.hypot(y1 - eye[1], z1 - eye[2]) <= math.hypot(y0 - eye[1], z0 - eye[2])


def standing_path_clear(plan, eyes):
    """동기 보간 구간의 중점 거리에서 각 링크가 그릴 수 있는 최대 호 길이를 뺀다."""
    lengths = [math.dist(a, b) for a, b in zip(PIVOTS, [*PIVOTS[1:], PANEL])]
    points = [plan.q_from, *plan.waypoints, plan.q_goal]
    for start, end in zip(points, points[1:]):
        dq = np.cumsum(np.subtract(end, start)[1:4])
        span = sum(length * abs(angle) for length, angle in zip(lengths, dq))
        pending = [(np.asarray(start), np.asarray(end), span)]
        while pending:
            a, b, arc = pending.pop()
            mid = (a+b)/2
            yz = panel(mid)[:2]
            spare = min(math.dist(yz, eye[1:]) for eye in eyes) - LIMIT["min_m"]
            if not math.isfinite(spare + arc):
                return False
            if spare >= arc/2:
                continue
            if spare < 0 or arc <= 1e-8:  # 하한을 입증하지 못하면 기다린다
                return False
            pending.extend(((a, mid, arc/2), (mid, b, arc/2)))
    return True


class Tracking:
    """10 Hz 관측만으로 이동과 정착을 구분한다. 정답·전환 시각은 받지 않는다."""

    def __init__(self, person, stored=STORED):
        self.stored = stored
        self.seated_z = None
        self.monitor = PostureMonitor(person)
        self.previous = center(person)
        self.last_move = None
        self.rising = self.from_recline = self.approached = False

    def update(self, person, t, q, *, command=None, ratio=None, following=False):
        m = self.monitor
        events = m.update(person, t)
        here = center(person)
        dy, dz = here[1] - self.previous[1], here[2] - self.previous[2]
        self.previous = here
        # 흔들림 최대 차 1 mm보다 큰 관측 변화. 숙임은 경고 전에도 추종하지 않는다.
        threshold = CFG["motion"]["moving_m"]
        moving = math.hypot(dy, dz) > threshold
        standing = CFG["standing"]
        if moving:
            self.last_move = t
            rising = dz > threshold
            if rising and not self.rising:
                self.from_recline = panel(q)[2] > G32/2
            self.rising = rising
        held = 0. if self.last_move is None else round(t - self.last_move, 6)
        direction = None
        rise = person.eye[2] - self.seated_z if self.seated_z is not None else 0.
        limit = standing["recline_rise_m" if self.from_recline else "sit_rise_m"]
        returning = (self.stored is not None and self.from_recline and self.rising and
                     person.eye[1] <= self.stored[0][1] + standing["recline_rise_m"])
        closing = dz < -threshold or (dy > threshold and not returning)
        if held >= CFG["follow"]["approach_hold_s"]:
            self.approached = self.rising = False
        elif closing and (following or (self.rising and (not self.from_recline or rise > limit))):
            self.approached = True
        if self.stored is not None and self.rising and moving and rise > limit and not self.approached:
            guess = plan_move(q if command is None else command, *self.stored, segment_ok, ratio)
            if guess.result == "ok":
                direction = any(toward(q, guess.q_goal, x) for x in (person.eye, here))
                if direction and rise > standing["sit_rise_m"] and standing_path_clear(
                        guess, (person.eye, self.stored[0])):
                    direction = False
        if m.lean.candidate(person) or not person.face_visible:
            moving, held, direction = False, 0., None
        return events, moving, held, direction, closing


def plan_retreat(start, ratio):
    """기대기 위치에서 상대 이동한다. J4 여유가 작으면 위쪽으로 물린다."""
    from eye_level_arm.control.motion import plan_route
    pose = CFG["pose_deg"]
    delta = np.subtract(pose["retreat"], pose["recline"])
    required = panel(np.radians(pose["retreat"]))[0] - panel(np.radians(pose["recline"]))[0]
    for bend in (delta[2], -delta[2]):
        delta[2] = bend
        goal = np.degrees(start) + delta
        goal[3] = min(goal[3], CFG["joint"]["j4_max_deg"])
        q = np.radians(goal)
        if panel(q)[0]-panel(start)[0] < required-1e-10:
            continue
        plan = plan_route(start, [q], segment_ok, ratio)
        if (plan.result == "ok" and sum(plan.durations_s) <= CFG["motion"]["retreat_s"] + 1e-9
                and plan_descent(q, REST, descent_segment_ok, ratio).result == "ok"):
            return plan
    from eye_level_arm.interfaces import MovePlan
    return MovePlan("blocked", None, q_from=tuple(start), reason="후퇴 거리 또는 시간 한도")


class Executor:
    """계획 시간 그대로 사다리꼴 명령을 내고, 멈출 때는 명령 속도에서 150 ms 직선 감속한다."""

    def __init__(self, q0):
        self.q_cmd = np.array(q0, float)
        self.route = None       # (출발, 지날 자세들, 구간 시간, 시작 시각). 시간상 끝나면 마지막 명령을 낸 뒤 비운다
        self.ramp = None        # (감속 시작 시각, 시작 속도)

    def start(self, plan, t, descent=False):
        self.descent = descent
        pts = [np.array(x) for x in (*plan.waypoints, plan.q_goal)]
        self.route, self.ramp = (np.array(plan.q_from), pts, plan.durations_s, t), None

    def running(self, t):
        return self.route is not None and t - self.route[3] < sum(self.route[2])

    def busy(self, t):
        return self.running(t) or self.ramp is not None

    def stop(self, t):
        if self.running(t):
            q0, pts, durs, t0 = self.route
            v = (route_command(q0, pts, durs, t - t0, self.descent) - route_command(q0, pts, durs, max(0.0, t - t0 - DT), self.descent)) / DT
            self.ramp = (t, v)
        self.route = None

    def command(self, t):
        if self.route is not None:
            q0, pts, durs, t0 = self.route
            self.q_cmd = route_command(q0, pts, durs, min(t - t0, sum(durs)), self.descent)
            if t - t0 >= sum(durs):
                self.route = None   # 끝난 경로를 남겨 두면 다음 하강 계획을 막는다
        elif self.ramp is not None:
            t_stop, v0 = self.ramp
            self.q_cmd = self.q_cmd + stop_velocity(v0, t - t_stop) * DT
            if t - t_stop >= DECEL:
                self.ramp = None
        return self.q_cmd


def at_rest_cmd(q):
    return bool(np.max(np.abs(np.asarray(q)[1:] - REST[1:])) < 1e-6)


def code_revision(root=ROOT):
    """실행 시작 시 코드와 계산 입력의 수정 여부를 기록한다. 출력 로그는 제외한다."""
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, text=True).strip()

    try:
        version = git("rev-parse", "--short", "HEAD")
        changed = git("status", "--porcelain", "--", "src", "config", "models",
                      "scenes", "pyproject.toml", "uv.lock")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"
    return version + ("-dirty" if changed else "")


def run(out_dir, script=None, return_check=None, *, seed=0, logs=None, height_cm=None):
    revision = code_revision()
    out = Path(out_dir)
    logs = Path(logs) if logs else out
    results = logs / "results.csv"
    if results.exists() and results.stat().st_size:
        with results.open(encoding="utf-8", newline="") as f:
            if next(csv.reader(f), None) != list(episode_summary([], seed, revision)):
                raise ValueError("results.csv 열이 다릅니다. 기존 로그를 보존하고 새 --logs 폴더를 지정하세요.")
    out.mkdir(parents=True, exist_ok=True)
    for f in ("events.jsonl", "trace.csv", "score.csv", "command.csv"):
        (out / f).unlink(missing_ok=True)
    stop_model = StopTorqueModel()
    sim = ArmSim(REST)
    if return_check is None:
        # 정전 복귀 판정 자료(미리 계산한 표)가 없어 복귀 시 사람 간격과 충돌 판정을 생략한다. 조용히 넘어가지 않고 한 번 남긴다
        log_event(out / "events.jsonl", 0.0, {"note": "정전 복귀 확인 생략",
                                              "reason": "목표 하강 계획은 검사하며 별도 사람 간격·충돌 판정 함수가 없다"})
    state_log = logs / f"run_{seed}.csv"
    state_log.unlink(missing_ok=True)
    sc = Scenario(script, seed, height_cm)
    ex = Executor(REST)
    trace, ok_series = [], []
    last_state = last_stop_input = None
    drop = 0.
    aligned_since = None
    pending_plan = active_plan = None
    want_target = None          # 이동 중 들어온 계획 요청: 감속해 멈춘 뒤 세운다
    comparing = False
    recline_goal = None
    finishing = False
    tracking = None
    person = direction = None
    descent_plan = None

    def target_plan(q, eye, gaze):
        return plan_move(q, eye, gaze, segment_ok, stop_model.ratio)

    def descent_refusal(t):
        nonlocal descent_plan
        if ex.ramp is not None:
            return "감속 중"
        if ex.route is not None or at_rest_cmd(ex.q_cmd):
            return None
        # 거부도 같은 명령각에서는 재계산하지 않는다. 실행은 최종 명령이 descend일 때만 한다.
        if descent_plan is None or descent_plan.q_from != tuple(ex.q_cmd):
            descent_plan = plan_descent(ex.q_cmd, REST, descent_segment_ok, stop_model.ratio)
            log_event(out / "events.jsonl", t, {"descend_plan": descent_plan.result,
                      "reason": descent_plan.reason, "durations_s": descent_plan.durations_s})
        if descent_plan.result != "ok":
            return descent_plan.reason or descent_plan.result
        return None

    fsm = Fsm(stop_ratio=stop_model.ratio, return_check=return_check, descent_refusal=descent_refusal)
    rest_logged = False
    steps = int(sc.end_t / DT)
    for k in range(steps + 1):
        t = k * DT
        sc.update(t)
        eye, gaze = sc.eye(t)
        sim.set_eye(eye)
        q_now = sim.q
        c, n = sim.screen()
        dist, err, tilt = alignment_error(c, n, eye, gaze)
        raw_err = err
        selected_drop = (drop or CFG["standing"]["default_mm"]) if sc.posture == "stand" else 0.
        err += selected_drop
        ok = all(alignment_checks(dist, err))
        ok_series.append((round(t, 3), sc.posture, int(ok)))
        if k % EVERY == 0:
            person = sc.sample(t, sim)
            if tracking is None:
                tracking = Tracking(person, sc.stored)
            if tracking.seated_z is None and t >= sc.register_t and person.face_visible:
                tracking.seated_z = person.eye[2]
            events, moving, held, direction, closing = tracking.update(
                person, t, q_now, command=ex.q_cmd, ratio=stop_model.ratio, following=active_plan is not None or comparing or finishing)
        # 보정 관측이 등록값의 센서 오차 안이면 등록된 높이를 유지한다.
        measured = np.array(person.eye, copy=True)
        if person.gaze[2] <= 0 and abs(measured[2]-tracking.stored[0][2]) <= CFG["standing"]["observation_noise_m"]:
            measured[2] = tracking.stored[0][2]
        observed_d, observed_e, _ = alignment_error(c, n, measured, person.gaze)
        observed_ok = all(alignment_checks(observed_d, observed_e + drop))
        aligned_since = (aligned_since if aligned_since is not None else t) if observed_ok else None
        person.palm_new = sc.palm(t)
        hb_ok = sc.heartbeat_ok(t)
        hb = heartbeat(t) if hb_ok else None
        stopped = bool(np.max(np.abs(np.degrees(sim.qd))) < CFG["motion"]["stopped_deg_s"])
        at_rest = not ex.busy(t) and bool(np.max(np.abs(np.degrees(q_now[1:] - REST[1:]))) < CFG["motion"]["arrival_deg"])
        if stopped and not ex.running(t):
            finishing = False
        stop_input = (sc.button(t), stopped)
        if stop_input != last_stop_input:
            log_event(out / "events.jsonl", t, {"button": stop_input[0], "stopped": stopped})
            last_stop_input = stop_input
        if sc.palm(t):
            log_event(out / "events.jsonl", t, {"palm": True})
        if want_target is not None and not ex.busy(t) and stopped:     # 명령 감속이 끝나고 관절도 멈춘 뒤
            pending_plan = target_plan(ex.q_cmd, *want_target)
            log_event(out / "events.jsonl", t, {"planner_version": 2, "eye": list(want_target[0]), "gaze": list(want_target[1]),
                                                 "from_rad": pending_plan.q_from, "goal_rad": pending_plan.q_goal,
                                                 "drop_mm": pending_plan.drop_mm, "plan": pending_plan.result, "reason": pending_plan.reason, "goal_deg": None if pending_plan.q_goal is None
                                                 else np.round(np.degrees(pending_plan.q_goal), 2).tolist(),
                                                 "durations_s": pending_plan.durations_s,
                                                 "joint_speed_deg_s": round(float(np.max(np.abs(np.degrees(sim.qd)))), 3)})
            want_target = None
        same_goal = False
        if comparing and active_plan is not None and not moving and held >= CFG["follow"]["approach_hold_s"]:
            comparing = False
            correction = target_plan(active_plan.q_from, measured, person.gaze)
            if correction.result == "ok" and correction.drop_mm:
                same_goal = can_keep_standing(active_plan.q_goal, measured, correction.drop_mm,
                                              correction.q_goal)
                if same_goal and correction.drop_mm != drop:
                    drop = correction.drop_mm
                    aligned_since = None
                    log_event(out / "events.jsonl", t, {
                        "kept": True, "eye": list(measured), "gaze": list(person.gaze),
                        "from_rad": active_plan.q_from, "goal_rad": active_plan.q_goal,
                        "drop_mm": drop})
        obs = Observation(
            t=t, person=person, events=events, person_closing=closing, finishing=finishing,
            last_heartbeat_s=t if hb_ok else sc.loss_t, button=stop_input[0], encoder_fault=False,
            gap_violation=False, gap_recovered=False, plan=pending_plan or active_plan,
            aligned=aligned_since is not None and t - aligned_since >= LIMIT["hold_s"],
            checks=SelfCheck(True, True, True), registered=t >= sc.register_t,
            same_standing_target=same_goal,
            at_recline=stopped and not ex.busy(t) and recline_goal is not None and bool(
                np.max(np.abs(np.degrees(q_now-recline_goal))) < CFG["motion"]["arrival_deg"]),
            stopped=stopped, at_rest=at_rest, q_now=tuple(q_now),
            posture_moving=moving, posture_held_s=held, move_toward_person=direction,
            stop_input_ok=hb["stop_input_ok"] if hb else True,
        )
        cmd = fsm.step(obs)
        if cmd.message:
            show_popup("알림", cmd.message)
        if cmd.state != last_state:
            log_event(out / "events.jsonl", t, {"state": cmd.state, "action": cmd.action, "message": cmd.message,
                                                 "target": cmd.target})
            write_result(state_log, dict(t_s=round(t, 3), state=cmd.state))
            if last_state == "S2" and cmd.state == "S1":
                tracking.monitor.suppress(person)
                events.posture_changed = False
            last_state = cmd.state
        submitted, pending_plan = obs.plan, None
        if cmd.action == "plan":
            aligned_since = None            # 새 목표: 기준 1 s 유지를 처음부터 다시 잰다
            comparing = cmd.target == "stored"
            target = sc.stored if cmd.target == "stored" else (measured, person.gaze)
            if ex.busy(t):
                ex.stop(t)                  # 움직이는 중이면 명령을 감속한다(속도 불연속 없음)
            want_target = target            # 명령 감속이 끝나고 관절이 멈춘 걸음에서 계획한다
            active_plan = None
        elif cmd.action == "move":
            if submitted is not active_plan:
                active_plan = submitted
                recline_goal = (np.asarray(submitted.q_goal)
                                if panel(submitted.q_goal)[2] > G32/2 else None)
                drop = active_plan.drop_mm
                aligned_since = None
                ex.start(active_plan, t)
        elif cmd.action == "retreat":
            if active_plan is None:
                recline_goal = None
                retreat = plan_retreat(ex.q_cmd, stop_model.ratio)
                duration = CFG["motion"]["retreat_s"]
                if retreat.result == "ok" and sum(retreat.durations_s) <= duration + 1e-9:
                    retreat.durations_s = (duration,)
                    ex.start(retreat, t)
                else:
                    log_event(out / "events.jsonl", t, {"retreat": "blocked"})
                    show_popup("후퇴 거부", "경로 또는 시간 한도")
                active_plan = retreat
        elif cmd.action == "descend":
            want_target = None
            if ex.route is None and ex.ramp is None and at_rest_cmd(ex.q_cmd):
                if not rest_logged:         # 이미 쉬는 자세: 계획하지 않고 그대로 둔다
                    log_event(out / "events.jsonl", t, {"descend_plan": "already_at_rest"})
                    rest_logged = True
            elif not ex.busy(t) and ex.route is None:
                ex.start(descent_plan, t, descent=True)
                descent_plan = None
                rest_logged = True
            active_plan = None
        else:   # hold 등
            if cmd.state != "S3":
                comparing = False
                want_target = None          # 계획 요청이 취소됐다(정지·연결 끊김 등)
            if (cmd.state not in ("S1", "S2") or not obs.reserve_ok or obs.follow_off or closing
                    or events.absent or events.head_forward or events.shoulder_forward or cmd.warning_sound):
                finishing = False
            elif active_plan is not None and cmd.finish_move:
                tracking.monitor.set_reference(person)
                events.posture_changed = False
                finishing = True            # 기준에 들어와 끝난 맞춤: 남은 사다리꼴을 그대로 마친다
            if ex.running(t) and not finishing:
                ex.stop(t)                  # 그 밖의 멈춤은 명령 속도에서 150 ms 감속
            active_plan = None
        if cmd.action in ("plan", "move", "descend", "retreat"):
            finishing = False
        q_cmd = ex.command(t)
        sim.step(q_cmd)
        if k % EVERY == 0:
            trace.append(dict(t=round(t, 3), state=cmd.state, action=cmd.action, posture=sc.posture,
                              eye_y=eye[1], eye_z=eye[2], shoulder_y=sc.shoulder(t)[0],
                              shoulder_z=sc.shoulder(t)[1], fraction=sc.fraction(t),
                              raw_err_mm=raw_err, drop_mm=selected_drop, tilt_deg=tilt, dist_m=dist, exact_distance=1, err_mm=round(err, 2), ok=int(ok), stopped=int(stopped),
                              button=int(stop_input[0]), link=int(hb_ok),
                              **{f"q{j + 1}_deg": round(math.degrees(v), 8) for j, v in enumerate(q_now)}))
        if 26.5 <= t <= 28.5:
            write_result(out / "command.csv", dict(t=round(t, 3), **{f"cmd{j + 1}_deg": round(math.degrees(v), 5) for j, v in enumerate(q_cmd)}))
    for row in trace:
        write_result(out / "trace.csv", row)
    (out / "ok_2ms.json").write_text(json.dumps(ok_series))
    rows = score(trace, sc, out)
    write_result(results, episode_summary(rows, seed, revision, sit_stand=script == SIT_STAND))
    return rows


def episode_summary(rows, seed, revision, *, sit_stand=False):
    """passed는 데모 채점 항목의 결합값이다. 미측정 안전 항목은 별도 열로 보존한다."""
    scope = ("R-01", "R-02", "R-03", "R-11", "R-12", "R-14", "R-15", "R-18")
    if sit_stand:
        scope = ("R-01", "R-02", "R-03", "R-14")
    tested = [r for r in rows if r["requirement"] in scope]
    complete = {r["requirement"] for r in tested} == set(scope)
    passed = complete and all(r["verdict"] in ("합격", "참고") for r in tested)
    summary = dict(seed=seed, passed=int(passed), revision=revision)
    for pose, name in zip(("sit", "recline", "stand"), ("앉기", "기대기", "서기")):
        for req, field in (("R-01", "distance_m"), ("R-02", "error_mm"), ("R-03", "entry_s"), ("R-14", "tilt_deg")):
            summary[f"{pose}_{field}"] = next((r["value"] for r in tested
                                               if r["requirement"] == req and r["item"].startswith(name)), "")
    for field, req, word in (("button_s","R-11","정지"), ("resume_s","R-12","재개"),
                             ("loss_s","R-18","정지"), ("rest_s","R-18","도착"), ("torque_ratio","R-15","토크")):
        summary[field] = next((r["value"] for r in tested if r["requirement"] == req and word in r["item"]), "")
    summary["failed"] = "|".join(r["item"] for r in tested if r["verdict"] in ("불합격", "미판정"))
    summary["scope"] = "sit_stand" if sit_stand else "demo_only"
    summary["scored_requirements"] = "|".join(scope)
    summary["unjudged"] = "|".join(sorted({
        req for r in rows if r["verdict"] == "미판정" for req in r["requirement"].split("·")
    }))
    collision = next((r for r in rows if r["requirement"] == "R-22"), None)
    summary["collision_count"] = collision["value"] if collision else ""
    summary["collision_verdict"] = collision["verdict"] if collision else "미판정"
    return summary


def _row(item, req, value, unit, verdict, note=""):
    return dict(item=item, requirement=req, value="" if value is None else value, unit=unit, verdict=verdict, note=note)


def score(trace, sc, out, *, fixed_drop=None):
    """같은 기록에서 요구별로 채점한다. 값과 판정을 다른 열에 두고, 대본이 다루지 않은 요구는 "미판정"이다.

    입력 시각은 대본의 예정이 아니라 기록에 실제로 남은 값(정지 입력·연결 열, 손바닥 사건)을 쓴다."""
    rows = []
    events = []
    ev_path = Path(out) / "events.jsonl"
    if ev_path.exists():
        events = [json.loads(x) for x in ev_path.read_text(encoding="utf-8").splitlines() if x.strip()]
    plans = [e["t"] for e in events if e.get("action") == "plan"]
    palms = sorted(e["t"] for e in events if e.get("palm"))
    trace = [{**r, **{k: float(r[k]) for k in r if k not in ("state", "action", "posture")}} for r in trace]
    tol_m, tol_mm = 1e-4, 0.01  # 맞춤 표시 모순 검사 전용. 끝점 합격 범위에는 적용하지 않는다.

    def measured_ok(r):
        inside = LIMIT["min_m"] + tol_m <= r["dist_m"] <= LIMIT["max_m"] - tol_m and abs(r["err_mm"]) <= LIMIT["error_mm"] - tol_mm
        outside = not (LIMIT["min_m"] - tol_m <= r["dist_m"] <= LIMIT["max_m"] + tol_m and abs(r["err_mm"]) <= LIMIT["error_mm"] + tol_mm)
        return inside, outside

    if fixed_drop not in (None, 0, 50):
        raise ValueError("고정 비교는 0 또는 50 mm")

    def supported(plan, drop):
        if plan.get("drop_mm") != drop:
            return False
        if "goal_rad" not in plan:  # 이전 기록은 등록 눈높이와 반올림한 목표각만 남았다.
            return math.isclose(standing_drop(*sc.stored), drop, abs_tol=1e-6)
        eye, gaze = plan["eye"], plan["gaze"]
        if not all(math.isfinite(v) for v in (*eye, *gaze)) or len(eye) != 3 or len(gaze) != 3:
            return False
        # 높이만으로 부족한 경우까지 같은 출발각에서 거리 제한 후보를 재현한다.
        replay = plan_move(plan["from_rad"], eye, gaze, segment_ok, StopTorqueModel().ratio)
        if replay.result != "ok" or replay.drop_mm != drop:
            return False
        if plan.get("kept"):
            return can_keep_standing(plan["goal_rad"], eye, drop, replay.q_goal)
        if np.allclose(replay.q_goal, plan["goal_rad"], atol=1e-10, rtol=0):
            return True
        if "planner_version" in plan:
            return False
        older = plan_move(plan["from_rad"], eye, gaze, segment_ok, StopTorqueModel().ratio,
                          replay_legacy=True)
        return (older.result == "ok" and older.drop_mm == drop
                and np.allclose(older.q_goal, plan["goal_rad"], atol=1e-10, rtol=0))

    def corrections_valid(samples):
        # 등록 명령 → 계획 승인 → 한 번의 실측 보정 순서만 허용한다.
        if not any(e.get("kept") for e in events):
            return True
        if not samples or any(a["t"] > b["t"] for a, b in zip(events, events[1:])):
            return False
        requested = None
        first_request = True
        active = None
        by_time = {r["t"]: r for r in samples}
        noise = CFG["standing"]["observation_noise_m"]
        stored, gaze = sc.stored
        settled = next((row["t"] for row in samples if row.get("fraction", 0) >= 1-1e-9), None)
        for e in events:
            if e.get("kept"):
                r = by_time.get(e["t"])
                if (not active or not r or r["action"] != "move" or e["t"] <= active["t"]
                        or settled is None or e["t"] != round(settled+CFG["follow"]["approach_hold_s"], 3)
                        or any(e.get(k) != active.get(k) for k in ("from_rad", "goal_rad", "gaze"))
                        or not e.get("goal_rad") or len(e.get("eye", ())) != 3):
                    return False
                x, y, z = e["eye"]
                snapped = z == stored[2] and abs(z-r["eye_z"]) <= 2*noise
                if (x != stored[0] or abs(y-r["eye_y"]) > noise
                        or not (snapped or (abs(z-stored[2]) > noise and abs(z-r["eye_z"]) <= noise))):
                    return False
                following = next((row for row in samples if row["t"] > e["t"]), None)
                if (not following or following["drop_mm"] == r["drop_mm"]
                        or not supported(active, r["drop_mm"])
                        or not supported(e, following["drop_mm"])):
                    return False
                active = None
            elif "action" in e:
                requested = None
                if e["action"] == "plan" and e["t"] >= samples[0]["t"]:
                    if first_request and e.get("target") == "stored":
                        requested = e["t"]
                    first_request = False
                active = None
            elif "plan" in e:
                registered = (requested is not None and requested < e["t"] and e["plan"] == "ok"
                              and e.get("eye") == list(stored) and e.get("gaze") == list(gaze))
                active = e if registered else None
                requested = None
            elif e.get("button") or e.get("stopped") or e.get("cancel"):
                requested = None
                active = None
        return True

    def valid_drop(samples):
        if fixed_drop is None and not corrections_valid(samples):
            return False
        checked = set()
        config = CFG["standing"]
        for r in samples:
            drop = fixed_drop if fixed_drop is not None else r.get("drop_mm", math.nan)
            if fixed_drop is None and not config["default_mm"] <= drop <= config["max_mm"]:
                return False
            if "raw_err_mm" in r and not math.isclose(r["raw_err_mm"]+drop, r["err_mm"], abs_tol=0.005000001):
                return False
            if fixed_drop is None and drop > config["default_mm"]:
                plan = next((a for a in reversed(events) if
                             (a["t"] <= r["t"] and a.get("plan") == "ok") or
                             (a["t"] < r["t"] and a.get("kept"))), {})
                key = (plan.get("t"), drop)
                if key not in checked:
                    if not supported(plan, drop):
                        return False
                    checked.add(key)
        return True

    def entry(start, end, posture):
        sel = [r for r in trace if start <= r["t"] < end and r["posture"] == posture]
        bad = [r["t"] for r in sel if (r["ok"] and measured_ok(r)[1]) or (not r["ok"] and measured_ok(r)[0])]
        # 최초 진입은 제어기가 원값으로 계산한 맞춤 신호를 사용한다. 끝점은 별도로 검증한다.
        e = first_stable_entry([r["t"] for r in sel], [r["ok"] for r in sel])
        last = sel[-1] if sel else None
        return (None if e is None else round(e - start, 9)), last, bad, sel

    align = []
    first_palm = palms[0] if palms else None
    changes = [*sc.changes, (sc.end_t, None)]
    windows = [("앉기(손바닥 승인부터)", first_palm, changes[0][0], "sit")]
    labels = {"recline": "기대기(따라가기, 1 s 유지 뒤 출발부터)",
              "stand": "서기(따라가기, 일어서기 시작부터)"}
    for (start, posture), (end, _) in zip(changes, changes[1:]):
        if posture in labels:
            windows.append((labels.pop(posture), start, end, posture))
    for name, start, end, posture in windows:
        if start is None:
            rows.append(_row(name + " 최초 진입", "R-03", None, "s", "미판정", "기록에 손바닥 없음"))
            align.append(False)
            continue
        if "유지 뒤" in name:
            start = next((p for p in plans if start <= p < end), start)
        e, last, bad, samples = entry(start, end, posture)
        note = f"기록 불일치: 맞춤 표시와 거리·오차가 다른 표본 {len(bad)}개" if bad else ""
        # 대본의 첫 앉기는 쉬기 출발이다. 시간은 기록하되 6초 기한에서 제외한다.
        from_rest = posture == "sit"
        ok3 = e is not None and not bad and (from_rest or within_deadline(e))
        verdict = "참고" if from_rest and ok3 else ("합격" if ok3 else "불합격")
        if from_rest:
            note = ("쉬기 출발 · 6초 기한 제외 " + note).strip()
        rows.append(_row(name + " 최초 진입", "R-03", e, "s", verdict, note))
        ok1 = ok2 = False
        if last is not None:
            distance = last["dist_m"]
            drop = (last.get("drop_mm", 0) if fixed_drop is None else fixed_drop) if posture == "stand" else 0
            error = last["raw_err_mm"] + drop if "raw_err_mm" in last else last["err_mm"]
            ok1, ok2 = alignment_checks(distance, error)
            unknown1 = not last.get("exact_distance") and distance in (LIMIT["min_m"], LIMIT["max_m"])
            unknown2 = "raw_err_mm" not in last and abs(error) == LIMIT["error_mm"]
            if bad or (not last["ok"] and ok1 and ok2 and not (unknown1 or unknown2)):
                ok1 = ok2 = False
            if posture == "stand" and not valid_drop(samples):
                ok2 = False
                note = (note + " 서기 내림 범위·원오차·선택 근거 불일치").strip()
            for req, label, value, unit, passed, unknown in (
                    ("R-01", " 거리", round(distance, 4), "m", ok1, unknown1),
                    ("R-02", " 높이 오차", round(error, 2), "mm", ok2, unknown2)):
                verdict = "미판정" if unknown else ("합격" if passed else "불합격")
                rows.append(_row(name + label, req, value, unit, verdict, "경계 원값 없음" if unknown else note))
            ok1, ok2 = ok1 and not unknown1, ok2 and not unknown2
        # 끝까지 자세를 유지했을 때의 실제 면 오차. 계획이 대체 경로여도 10°를 그대로 적용한다.
        final = next((r for r in reversed(trace) if start <= r["t"] < end and r["posture"] == posture), None)
        angle = final.get("tilt_deg") if final else None
        verdict14 = "미판정" if angle is None else ("합격" if abs(angle) <= LIMIT["tilt_deg"] else "불합격")
        rows.append(_row(name + " 면 오차", "R-14", round(angle, 4) if angle is not None else None, "deg", verdict14))
        align.append(ok3 and ok1 and ok2)

    within = CFG["safety"]["stop_within_s"]
    r11 = False
    # 변화가 있는 제어 주기와 10 Hz 표본을 함께 확인한다. 구판에는 표본만 있다.
    edges = [e for e in events if "button" in e and "stopped" in e]
    timeline = sorted([*edges, *trace], key=lambda r: r["t"])
    pressed = [r for r in timeline if r.get("button")]
    if pressed and not any(r.get("button") for r in trace):
        # 표본 사이의 짧은 누름은 유효하다. 같은 시각의 기록이 서로 모순되면 미판정이다.
        if any(r["t"] == pressed[0]["t"] for r in trace):
            pressed = []
    if pressed:
        # 한 번의 누름을 여러 표본으로 세지 않는다. 복귀 전 재누름도 새 해제를 요구한다.
        starts = [r for i, r in enumerate(timeline)
                  if r["button"] and (not i or not timeline[i-1]["button"])]
        returns = sorted(r["t"] for r in [*events, *trace] if r.get("state") == "S1")
        delays, resumes, failures11, failures12 = [], [], [], []
        for start in starts:
            b_on = start["t"]
            resumed = next((t for t in returns if t >= b_on), None)
            until = resumed if resumed is not None else timeline[-1]["t"]
            window = [r for r in timeline if b_on <= r["t"] <= until]
            stop_t = next((r["t"] for r in window if r["stopped"]), None)
            kept = (stop_t is not None and (resumed is None or stop_t < resumed)
                    and all(r["stopped"] for r in window if r["t"] >= stop_t))
            if not start["stopped"]:
                if stop_t is not None:
                    delays.append(round(stop_t - b_on, 9))
                if stop_t is None or stop_t > b_on + within:
                    failures11.append(f"{b_on}초 입력 후 정지 기한 초과")
            if stop_t is not None and not kept:
                failures11.append(f"{b_on}초 입력 후 정지 유지 실패")
            last_press = max(r["t"] for r in window if r["button"])
            released = next((r["t"] for r in window if r["t"] > last_press and not r["button"]), None)
            approved = (resumed is not None and released is not None and kept
                        and any(max(released, stop_t) < p <= resumed for p in palms))
            if approved:
                resumes.append(resumed)
            else:
                failures12.append(f"{b_on}초 입력 후 해제·정지 유지·새 손바닥·대기 복귀 순서 미충족")
        r11 = bool(delays) and not failures11
        note = " / ".join(failures11) or ("" if delays else "입력 때 이미 멈춰 있음")
        rows.append(_row("이동 중 PC 정지 입력부터 정지", "R-11", max(delays, default=None), "s",
                         "불합격" if failures11 else ("합격" if r11 else "미판정"), note))
        rows.append(_row("해제·정지 확인 뒤 새 손바닥으로 재개", "R-12",
                         None if failures12 else max(resumes), "s",
                         "불합격" if failures12 else "합격", " / ".join(failures12)))
    else:
        rows.append(_row("PC 정지 입력부터 정지", "R-11", None, "", "미판정", "기록에 정지 입력 없음"))
        rows.append(_row("해제·정지 확인 뒤 새 손바닥으로 재개", "R-12", None, "", "미판정", "기록에 정지 입력 없음"))

    lost = [r for r in trace if "link" in r and not r["link"]]
    loss_t = lost[0]["t"] if lost else (None if "link" in (trace[0] if trace else {}) else getattr(sc, "loss_t", None))
    if loss_t is not None:
        after = [r for r in trace if r["t"] >= loss_t]
        moving = bool(after) and not after[0]["stopped"]
        stop_t = next((r["t"] for r in after if r["state"] == "S6" and r["stopped"]), None)
        dt = None if stop_t is None else round(stop_t - loss_t, 2)
        r18 = moving and stop_t is not None and stop_t <= loss_t + within
        rows.append(_row("이동 중 PC 연결 끊김부터 정지", "R-18", dt, "s", "합격" if r18 else ("미판정" if not moving else "불합격"),
                         "" if moving else "끊김 때 이미 멈춰 있음"))
        rest = np.degrees(REST)
        rest_t = next((r["t"] for r in after
                       if all(abs(r[f"q{j}_deg"] - rest[j - 1]) < CFG["motion"]["arrival_deg"] for j in range(2, 7))), None)
        rows.append(_row("외장 전원으로 쉬는 자세 도착(J2~J6)", "R-18", None if rest_t is None else round(rest_t - loss_t, 2),
                         "s", "합격" if rest_t is not None else "불합격"))
    else:
        rows.append(_row("PC 연결 끊김부터 정지", "R-18", None, "", "미판정", "기록에 연결 끊김 없음"))

    model = StopTorqueModel()
    q = np.radians([[r[f"q{j}_deg"] for j in range(1, 7)] for r in trace])
    tt = np.array([r["t"] for r in trace])
    v = np.gradient(q, tt, axis=0)
    a = np.gradient(v, tt, axis=0)
    margin = np.asarray(CFG["drive"]["current_limit_nm"]) / CFG["drive"]["torque_margin"]
    worst = max(float(np.max(np.abs(model.torque(qi, vi, ai)[1:4]) / margin)) for qi, vi, ai in zip(q, v, a))
    rows.append(_row("실행 궤적 필요 토크 × 1.35 ÷ 전류 한도 최대", "R-15", round(worst, 3), "비율",
                     "합격" if worst <= 1.0 else "불합격"))
    r15 = len(align) == 3 and all(align) and bool(r11) and worst <= 1.0
    joint_verdict = "미판정" if len(align) < 3 else ("합격" if r15 else "불합격")
    rows.append(_row("2.5 kg 화면으로 R-01~03·R-11 동시 충족", "R-15", None, "", joint_verdict,
                     "" if r15 else "세 맞춤(거리·높이 오차·진입)·정지 입력·토크 가운데 합격이 아닌 것이 있음"))
    for req, why in [("R-06", "고개 내밂 사례 없음(상태 기계 처리만 함수 시험)"),
                     ("R-08·R-10", "사람·물건 간격 계산(clearances) 없음, 간격 위반은 이 대본에서 거짓 고정"),
                     ("R-13", "숙임 사례 없음(함수 시험만)"),
                     ("R-19", "이 대본에는 정전이 없어 미판정. 113번 거부와 185번 하강은 별도 통합 시험에서 확인")]:
        rows.append(_row("이 대본에서 다루지 않음", req, None, "", "미판정", why))
    rows.append(_row("충돌 수", "R-22", None, "건", "미판정", "충돌 감지 수단 미정으로 미측정"))
    for r in rows:
        write_result(Path(out) / "score.csv", r)
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(ROOT / "results" / "run"))
    ap.add_argument("--first", action="store_true", help="등록과 첫 맞춤만 11초간 실행")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--logs", type=Path, default=ROOT / "logs")
    a = ap.parse_args()
    if a.logs.resolve() == (ROOT / "logs").resolve():
        print("주의: 추적 파일 logs/results.csv에 추가하고 상태표를 교체합니다. "
              "별도 기록에는 --logs와 --out을 함께 지정하세요.", file=sys.stderr)
    script = SCRIPT[:2] + [(11., "end")] if a.first else None
    for r in run(a.out, script, seed=a.seed, logs=a.logs):
        print(r)


if __name__ == "__main__":
    main()
